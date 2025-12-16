#!/usr/bin/env python3
import numpy as np
import cv2
from typing import List, Tuple, Optional
import logging

try:
    from groundingdino.util.inference import load_model, load_image, predict, annotate
    GROUNDING_DINO_AVAILABLE = True
except ImportError:
    GROUNDING_DINO_AVAILABLE = False
    logging.warning("GroundingDINO not available. Install with: pip install groundingdino-py")

class GroundingDINOWrapper:
    """Wrapper for GroundingDINO object detection model"""

    def __init__(self,
                 model_config_path: Optional[str] = None,
                 model_checkpoint_path: Optional[str] = None,
                 box_threshold: float = 0.35,
                 text_threshold: float = 0.25):
        """
        Initialize GroundingDINO model

        Args:
            model_config_path: Path to model config (if None, uses default)
            model_checkpoint_path: Path to model checkpoint (if None, uses default)
            box_threshold: Box confidence threshold
            text_threshold: Text confidence threshold
        """
        self.box_threshold = box_threshold
        self.text_threshold = text_threshold
        self.model = None

        if GROUNDING_DINO_AVAILABLE:
            try:
                # Load model with default or custom paths
                if model_config_path and model_checkpoint_path:
                    self.model = load_model(model_config_path, model_checkpoint_path)
                else:
                    # Try to load default model (this might need adjustment based on installation)
                    self.model = self._load_default_model()

                logging.info("GroundingDINO model loaded successfully")
            except Exception as e:
                logging.error(f"Failed to load GroundingDINO model: {e}")
                self.model = None
        else:
            logging.error("GroundingDINO not available")

    def _load_default_model(self):
        """Load default GroundingDINO model - adjust paths as needed"""
        try:
            import torch

            # Use installed package config and system-wide model weights
            config_path = "/home/orin/.local/lib/python3.10/site-packages/groundingdino/config/GroundingDINO_SwinT_OGC.py"
            checkpoint_path = "/opt/models/groundingdino/groundingdino_swint_ogc.pth"

            model = load_model(config_path, checkpoint_path)

            # Move model to GPU if available
            if model is not None:
                if torch.cuda.is_available():
                    model = model.cuda()
                    logging.info("GroundingDINO model loaded and moved to GPU")
                else:
                    logging.info("GroundingDINO model loaded on CPU (CUDA not available)")

            return model
        except Exception as e:
            logging.error(f"Failed to load default model: {e}")
            return None

    # def detect_objects(self, image: np.ndarray, text_prompts: List[str]) -> List[Tuple[str, Tuple[int, int, int, int], float]]:
    #     """
    #     Detect objects in image using text prompts

    #     Args:
    #         image: Input image (BGR format)
    #         text_prompts: List of text descriptions to detect

    #     Returns:
    #         List of (object_name, bbox, confidence) tuples
    #         bbox format: (x1, y1, x2, y2)
    #     """
    #     if not GROUNDING_DINO_AVAILABLE or self.model is None:
    #         return self._dummy_detection(image, text_prompts)

    #     results = []

    #     try:
    #         # Convert BGR to RGB for GroundingDINO
    #         rgb_image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)

    #         # Convert to PIL Image format
    #         from PIL import Image as PILImage
    #         pil_image = PILImage.fromarray(rgb_image)

    #         # Use GroundingDINO's load_image function for proper preprocessing
    #         import tempfile
    #         import os

    #         # Save PIL image temporarily and use load_image
    #         with tempfile.NamedTemporaryFile(suffix='.jpg', delete=False) as temp_file:
    #             pil_image.save(temp_file.name)
    #             temp_path = temp_file.name

    #         try:
    #             from groundingdino.util.inference import load_image
    #             # processed_image, _ = load_image(temp_path)
    #             processed_image = load_image(temp_path)

    #             # Ensure proper data type
    #             import torch
    #             if hasattr(processed_image, 'float'):
    #                 processed_image = processed_image.float()

    #         finally:
    #             # Clean up temp file
    #             if os.path.exists(temp_path):
    #                 os.unlink(temp_path)

    #         # Move tensor to same device as model
    #         if torch.cuda.is_available() and isinstance(processed_image, torch.Tensor) and self.model is not None:
    #             device = next(self.model.parameters()).device
    #             processed_image = processed_image.to(device)

    #         for text_prompt in text_prompts:
    #             # Run detection with very low thresholds to get all possible detections
    #             boxes, logits, phrases = predict(
    #                 model=self.model,
    #                 image=processed_image,
    #                 caption=text_prompt,
    #                 box_threshold=0.01,  # Very low threshold to get all detections
    #                 text_threshold=0.01   # Very low threshold to get all detections
    #             )

    #             # Convert results to required format
    #             h, w = image.shape[:2]

    #             # Collect all detections for this prompt
    #             prompt_detections = []
    #             for box, logit, phrase in zip(boxes, logits, phrases):
    #                 # Convert normalized coordinates to pixel coordinates
    #                 x1 = int(box[0] * w)
    #                 y1 = int(box[1] * h)
    #                 x2 = int(box[2] * w)
    #                 y2 = int(box[3] * h)

    #                 confidence = float(logit)
    #                 prompt_detections.append((text_prompt, (x1, y1, x2, y2), confidence))

    #             # Always return the top detection if any exist
    #             if prompt_detections:
    #                 # Sort by confidence and take the best one
    #                 best_detection = max(prompt_detections, key=lambda x: x[2])
    #                 results.append(best_detection)
    #                 logging.info(f"Top detection for '{text_prompt}': confidence={best_detection[2]:.3f}")
    #             else:
    #                 # If absolutely no detections, create a reasonable guess in center of image
    #                 center_x, center_y = w // 2, h // 2
    #                 margin = min(w, h) // 4
    #                 fallback_bbox = (center_x - margin, center_y - margin, center_x + margin, center_y + margin)
    #                 fallback_detection = (text_prompt, fallback_bbox, 0.1)  # Low but non-zero confidence
    #                 results.append(fallback_detection)
    #                 logging.info(f"No detections found for '{text_prompt}', using fallback detection at center")

    #     except Exception as e:
    #         logging.error(f"Error during detection: {e}")

    #     return results

    def detect_objects(self, image: np.ndarray, text_prompts: List[str]) -> List[Tuple[str, Tuple[int, int, int, int], float]]:
        """
        Detect objects in image using text prompts.

        Returns:
            List of (object_name, bbox_xyxy, confidence)
            bbox format: (x1, y1, x2, y2) in pixel coords (clamped to image)
        """
        # GroundingDINO 미존재 또는 모델 미로드 시 더미로 대응
        if not GROUNDING_DINO_AVAILABLE or self.model is None:
            return self._dummy_detection(image, text_prompts)

        import logging
        import tempfile
        import os

        results: List[Tuple[str, Tuple[int, int, int, int], float]] = []

        try:
            import torch
            from groundingdino.util.inference import load_image, predict

            # OpenCV BGR -> RGB -> 임시파일 -> load_image() 사용
            rgb_image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
            from PIL import Image as PILImage
            pil_image = PILImage.fromarray(rgb_image)

            with tempfile.NamedTemporaryFile(suffix=".jpg", delete=False) as tmp:
                pil_image.save(tmp.name, format="JPEG")
                temp_path = tmp.name

            try:
                out = load_image(temp_path)
            finally:
                if os.path.exists(temp_path):
                    os.unlink(temp_path)

            # --- 다양한 버전의 load_image 반환형을 안전하게 처리: 재귀적으로 torch.Tensor만 추출 ---
            def _extract_tensor(x):
                if isinstance(x, torch.Tensor):
                    return x
                if isinstance(x, (list, tuple)):
                    for y in x:
                        t = _extract_tensor(y)
                        if t is not None:
                            return t
                return None

            processed_image = _extract_tensor(out)
            if processed_image is None:
                raise TypeError(f"load_image() returned {type(out)}; couldn't find torch.Tensor inside")

            # dtype/배치/장치 정리
            processed_image = processed_image.float()
            # 배치 차원이 없다면 [C,H,W] -> [1,C,H,W]
            if processed_image.dim() == 3:
                processed_image = processed_image.unsqueeze(0)

            device = next(self.model.parameters()).device
            processed_image = processed_image.to(device)
            logging.info(f"[GroundingDINO] tensor shape={tuple(processed_image.shape)}, dtype={processed_image.dtype}, device={processed_image.device}")

            H, W = image.shape[:2]

            # 보조 함수: confidence 정규화(sigmoid 필요 시 적용)
            import math
            def _to_conf(v) -> float:
                try:
                    fv = float(v)
                except Exception:
                    return 0.0
                if 0.0 <= fv <= 1.0:
                    return fv
                # logit처럼 보이면 sigmoid
                try:
                    return 1.0 / (1.0 + math.exp(-fv))
                except OverflowError:
                    return 0.0 if fv < 0 else 1.0

            # 보조 함수: 상자 좌표를 픽셀 단위 xyxy로 안전 변환
            def _to_xyxy_pixels(b):
                """
                b: 길이4 텐서/ndarray/리스트 (정규화 혹은 픽셀)
                우선 xyxy로 가정하고, 불합리하면 cxcywh로 재시도.
                """
                # 텐서 -> cpu numpy
                if hasattr(b, "detach"):
                    b = b.detach().cpu().numpy()
                b = list(map(float, b))
                if len(b) != 4:
                    return 0, 0, 0, 0

                def _clamp_xyxy(x1, y1, x2, y2):
                    x1 = int(max(0, min(W - 1, x1)))
                    y1 = int(max(0, min(H - 1, y1)))
                    x2 = int(max(0, min(W - 1, x2)))
                    y2 = int(max(0, min(H - 1, y2)))
                    # 최소 너비/높이 보장
                    if x2 <= x1:
                        x2 = min(W - 1, x1 + 1)
                    if y2 <= y1:
                        y2 = min(H - 1, y1 + 1)
                    return x1, y1, x2, y2

                maxv = max(abs(b[0]), abs(b[1]), abs(b[2]), abs(b[3]))
                # 정규화로 보이면 (<=1.2 여유)
                if maxv <= 1.2:
                    # 1) xyxy(정규화) 가정
                    x1, y1, x2, y2 = b[0] * W, b[1] * H, b[2] * W, b[3] * H
                    if x2 > x1 and y2 > y1:
                        return _clamp_xyxy(x1, y1, x2, y2)
                    # 2) cxcywh(정규화) 재시도
                    cx, cy, ww, hh = b
                    x1 = (cx - ww / 2.0) * W
                    y1 = (cy - hh / 2.0) * H
                    x2 = (cx + ww / 2.0) * W
                    y2 = (cy + hh / 2.0) * H
                    return _clamp_xyxy(x1, y1, x2, y2)
                else:
                    # 픽셀 단위로 보임
                    # 1) xyxy(픽셀) 가정
                    x1, y1, x2, y2 = b
                    if x2 > x1 and y2 > y1:
                        return _clamp_xyxy(x1, y1, x2, y2)
                    # 2) cxcywh(픽셀) 재시도
                    cx, cy, ww, hh = b
                    x1 = cx - ww / 2.0
                    y1 = cy - hh / 2.0
                    x2 = cx + ww / 2.0
                    y2 = cy + hh / 2.0
                    return _clamp_xyxy(x1, y1, x2, y2)

            # 각 텍스트 프롬프트별로 예측 수행
            for text_prompt in text_prompts:
                try:
                    # predict() 함수가 내부적으로 image[None]을 하므로,
                    # 배치 차원을 제거해서 전달
                    if processed_image.dim() == 4 and processed_image.size(0) == 1:
                        image_for_predict = processed_image.squeeze(0)  # [1,C,H,W] -> [C,H,W]
                    else:
                        image_for_predict = processed_image

                    boxes, logits, phrases = predict(
                        model=self.model,
                        image=image_for_predict,
                        caption=text_prompt,
                        box_threshold=self.box_threshold,
                        text_threshold=self.text_threshold,
                    )

                    # 텐서 정리
                    if hasattr(boxes, "detach"):
                        boxes_cpu = boxes.detach().cpu()
                    else:
                        # 리스트/넘파이 등으로 올 수도 있음
                        import numpy as _np
                        boxes_cpu = _np.array(boxes)

                    # logits를 동일한 길이의 리스트(float)로
                    confs: List[float] = []
                    if hasattr(logits, "detach"):
                        logits_cpu = logits.detach().cpu().tolist()
                    else:
                        logits_cpu = list(logits) if isinstance(logits, (list, tuple)) else []

                    for l in logits_cpu:
                        confs.append(_to_conf(l))

                    prompt_detections = []
                    n = min(len(boxes_cpu), len(confs)) if hasattr(boxes_cpu, "__len__") else 0
                    for i in range(n):
                        xyxy = _to_xyxy_pixels(boxes_cpu[i])
                        conf = confs[i]
                        prompt_detections.append((text_prompt, xyxy, conf))

                    if prompt_detections:
                        # 최고 신뢰도 하나만 선택
                        best = max(prompt_detections, key=lambda x: x[2])
                        results.append(best)
                        logging.info(f"Top detection for '{text_prompt}': bbox={best[1]}, conf={best[2]:.3f}")
                    else:
                        # 완전 무검출 시 - 아무것도 추가하지 않음
                        logging.info(f"No detections found for '{text_prompt}'")

                except Exception as e:
                    logging.error(f"Error during detection for '{text_prompt}': {e}")
                    # 개별 프롬프트 실패 시 - 아무것도 추가하지 않음
                    import traceback
                    logging.error(f"Traceback: {traceback.format_exc()}")

        except Exception as e:
            logging.error(f"Error during detection (outer): {e}")
            import traceback
            logging.error(f"Traceback: {traceback.format_exc()}")
            # 실패 시 빈 리스트 반환
            return []

        return results

    def _dummy_detection(self, image: np.ndarray, text_prompts: List[str]) -> List[Tuple[str, Tuple[int, int, int, int], float]]:
        """
        Dummy detection for testing when GroundingDINO is not available
        Returns fake detections in different areas of the image
        """
        logging.warning("Using dummy detection - GroundingDINO not available")

        h, w = image.shape[:2]
        results = []

        # Generate different dummy locations for each object
        locations = [
            (w//4, h//4, w//2, h//2),      # Top-left area
            (w//2, h//4, 3*w//4, h//2),    # Top-right area
            (w//4, h//2, w//2, 3*h//4),    # Bottom-left area
            (w//2, h//2, 3*w//4, 3*h//4),  # Bottom-right area
            (w//3, h//3, 2*w//3, 2*h//3),  # Center area
        ]

        for i, prompt in enumerate(text_prompts):
            if i < len(locations):
                x1, y1, x2, y2 = locations[i]
            else:
                # Fallback for more than 5 objects
                offset = (i - len(locations)) * 30
                x1 = w // 2 - 80 + offset
                y1 = h // 2 - 80 + offset
                x2 = w // 2 + 80 + offset
                y2 = h // 2 + 80 + offset

            # Ensure bounds are within image
            x1 = max(5, min(x1, w-5))
            y1 = max(5, min(y1, h-5))
            x2 = max(x1+50, min(x2, w-5))
            y2 = max(y1+50, min(y2, h-5))

            # Vary confidence for testing
            confidence = 0.6 + (i * 0.1) % 0.3

            results.append((prompt, (x1, y1, x2, y2), confidence))
            logging.info(f"Dummy detection: {prompt} at ({x1}, {y1}, {x2}, {y2}) conf={confidence:.2f}")

        return results

    def is_available(self) -> bool:
        """Check if GroundingDINO model is available and loaded"""
        return GROUNDING_DINO_AVAILABLE and self.model is not None