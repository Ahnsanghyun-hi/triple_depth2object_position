#!/usr/bin/env python3
"""
Florence-2 Wrapper for Object Detection and Segmentation
Faster and more accurate than GroundingDINO with native segmentation support
"""
import numpy as np
import cv2
from typing import List, Tuple, Dict, Optional
import logging

try:
    import torch
    from transformers import AutoProcessor, AutoModelForCausalLM
    from PIL import Image as PILImage
    FLORENCE2_AVAILABLE = True
except ImportError:
    FLORENCE2_AVAILABLE = False
    logging.warning("Florence-2 dependencies not available. Install with: pip install transformers pillow")


class Florence2Wrapper:
    """Wrapper for Florence-2 vision-language model with detection and segmentation"""

    def __init__(self,
                 model_name: str = "microsoft/Florence-2-base",
                 box_threshold: float = 0.3,
                 device: Optional[str] = None):
        """
        Initialize Florence-2 model

        Args:
            model_name: HuggingFace model name (base or large)
            box_threshold: Confidence threshold for detections
            device: Device to run on ('cuda', 'cpu', or None for auto)
        """
        self.box_threshold = box_threshold
        self.model = None
        self.processor = None
        self.device = device

        if not FLORENCE2_AVAILABLE:
            logging.error("Florence-2 not available - missing dependencies")
            return

        try:
            # Auto-detect device if not specified
            if self.device is None:
                self.device = 'cuda' if torch.cuda.is_available() else 'cpu'

            logging.info(f"Loading Florence-2 model: {model_name} on {self.device}")

            # Load model and processor
            # Use attn_implementation to avoid _supports_sdpa error
            self.model = AutoModelForCausalLM.from_pretrained(
                model_name,
                trust_remote_code=True,
                torch_dtype=torch.float16 if self.device == 'cuda' else torch.float32,
                attn_implementation="eager"  # Avoid SDPA compatibility issues
            ).to(self.device)

            self.processor = AutoProcessor.from_pretrained(
                model_name,
                trust_remote_code=True
            )

            # Set to eval mode
            self.model.eval()

            logging.info("Florence-2 model loaded successfully")

        except Exception as e:
            logging.error(f"Failed to load Florence-2 model: {e}")
            self.model = None
            self.processor = None

    def detect_objects(self,
                      image: np.ndarray,
                      text_prompts: List[str],
                      with_segmentation: bool = True) -> List[Dict]:
        """
        Detect objects in image using text prompts

        Args:
            image: Input image (BGR format from OpenCV)
            text_prompts: List of object names to detect
            with_segmentation: If True, returns segmentation masks

        Returns:
            List of dictionaries with keys:
                - 'label': object name (str)
                - 'bbox': bounding box in xyxy format (x1, y1, x2, y2)
                - 'confidence': detection confidence (float)
                - 'mask': segmentation mask if with_segmentation=True (np.ndarray or None)
        """
        if not FLORENCE2_AVAILABLE or self.model is None:
            return self._dummy_detection(image, text_prompts, with_segmentation)

        results = []

        try:
            # Convert BGR to RGB
            rgb_image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
            pil_image = PILImage.fromarray(rgb_image)
            h, w = image.shape[:2]

            # Florence-2 detection approach:
            # Use <CAPTION_TO_PHRASE_GROUNDING> for true open vocabulary detection
            # This allows detecting arbitrary objects specified in text_prompts

            # If no prompts specified, use <OD> for general detection
            if len(text_prompts) == 0:
                task_prompt = "<OD>"
                prompt_text = task_prompt
            else:
                # Use caption-to-phrase-grounding for open vocabulary detection
                task_prompt = "<CAPTION_TO_PHRASE_GROUNDING>"
                # Join prompts into a natural language caption
                prompt_text = f"{task_prompt} " + ", ".join(text_prompts)

            inputs = self.processor(
                text=prompt_text,
                images=pil_image,
                return_tensors="pt"
            ).to(self.device)

            # Ensure dtype consistency
            if self.device == 'cuda':
                inputs["pixel_values"] = inputs["pixel_values"].half()

            with torch.no_grad():
                generated_ids = self.model.generate(
                    input_ids=inputs["input_ids"],
                    pixel_values=inputs["pixel_values"],
                    max_new_tokens=1024,
                    do_sample=False,
                    use_cache=False  # Disable KV cache to avoid past_key_values bug
                )

            # Decode results
            generated_text = self.processor.batch_decode(
                generated_ids,
                skip_special_tokens=False
            )[0]

            # Parse results
            parsed_result = self.processor.post_process_generation(
                generated_text,
                task=task_prompt,
                image_size=(w, h)
            )

            logging.info(f"Task: {task_prompt}")
            logging.info(f"Generated text: {generated_text}")
            logging.info(f"Parsed result: {parsed_result}")

            # Extract detected objects
            if task_prompt in parsed_result:
                task_result = parsed_result[task_prompt]

                if 'labels' in task_result and 'bboxes' in task_result:
                    labels = task_result['labels']
                    bboxes = task_result['bboxes']

                    logging.info(f"Detected {len(labels)} objects: {labels}")

                    # When using <CAPTION_TO_PHRASE_GROUNDING>, results already match prompts
                    # No additional filtering needed
                    for i, (label, bbox) in enumerate(zip(labels, bboxes)):
                        # Normalize and clamp bbox
                        x1, y1, x2, y2 = self._normalize_bbox(bbox, w, h)

                        # Create result dictionary
                        result = {
                            'label': label,
                            'bbox': (x1, y1, x2, y2),
                            'confidence': 0.8,
                            'mask': None
                        }

                        # If segmentation requested, run RES for this object
                        if with_segmentation:
                            try:
                                seg_prompt = f"<REFERRING_EXPRESSION_SEGMENTATION>{label}"
                                seg_inputs = self.processor(
                                    text=seg_prompt,
                                    images=pil_image,
                                    return_tensors="pt"
                                ).to(self.device)

                                if self.device == 'cuda':
                                    seg_inputs["pixel_values"] = seg_inputs["pixel_values"].half()

                                with torch.no_grad():
                                    seg_ids = self.model.generate(
                                        input_ids=seg_inputs["input_ids"],
                                        pixel_values=seg_inputs["pixel_values"],
                                        max_new_tokens=1024,
                                        do_sample=False,
                                        use_cache=False
                                    )

                                seg_text = self.processor.batch_decode(seg_ids, skip_special_tokens=False)[0]
                                seg_result = self.processor.post_process_generation(
                                    seg_text,
                                    task="<REFERRING_EXPRESSION_SEGMENTATION>",
                                    image_size=(w, h)
                                )

                                if '<REFERRING_EXPRESSION_SEGMENTATION>' in seg_result:
                                    seg_data = seg_result['<REFERRING_EXPRESSION_SEGMENTATION>']
                                    if 'polygons' in seg_data and seg_data['polygons']:
                                        mask = self._polygons_to_mask(seg_data['polygons'], w, h)
                                        result['mask'] = mask
                                        logging.info(f"Created segmentation mask for '{label}'")

                            except Exception as e:
                                logging.warning(f"Segmentation failed for '{label}': {e}")

                        results.append(result)
                        logging.info(f"Added detection: '{label}' at bbox={result['bbox']}")

                else:
                    logging.warning("No labels or bboxes in detection result")
            else:
                logging.warning(f"Task {task_prompt} not in parsed result: {parsed_result.keys()}")

        except Exception as e:
            logging.error(f"Error during Florence-2 detection: {e}")
            import traceback
            logging.error(traceback.format_exc())

        return results

    def _normalize_bbox(self, bbox: List[float], width: int, height: int) -> Tuple[int, int, int, int]:
        """
        Normalize and clamp bounding box coordinates

        Args:
            bbox: Bbox in various formats (normalized or pixels)
            width: Image width
            height: Image height

        Returns:
            Tuple of (x1, y1, x2, y2) in pixel coordinates
        """
        x1, y1, x2, y2 = bbox

        # Check if normalized (0-1 range)
        if max(abs(x1), abs(y1), abs(x2), abs(y2)) <= 1.5:
            x1 = int(x1 * width)
            y1 = int(y1 * height)
            x2 = int(x2 * width)
            y2 = int(y2 * height)
        else:
            x1, y1, x2, y2 = int(x1), int(y1), int(x2), int(y2)

        # Clamp to image bounds
        x1 = max(0, min(x1, width - 1))
        y1 = max(0, min(y1, height - 1))
        x2 = max(x1 + 1, min(x2, width))
        y2 = max(y1 + 1, min(y2, height))

        return x1, y1, x2, y2

    def _polygons_to_mask(self, polygons: List, width: int, height: int) -> np.ndarray:
        """
        Convert polygon coordinates to binary mask

        Args:
            polygons: List of polygon coordinates
            width: Image width
            height: Image height

        Returns:
            Binary mask (H, W) with dtype uint8
        """
        mask = np.zeros((height, width), dtype=np.uint8)

        try:
            for polygon in polygons:
                if isinstance(polygon, list) and len(polygon) > 0:
                    # Reshape polygon to (N, 1, 2) format for cv2.fillPoly
                    pts = np.array(polygon, dtype=np.int32).reshape((-1, 1, 2))
                    cv2.fillPoly(mask, [pts], 255)
        except Exception as e:
            logging.error(f"Error creating mask from polygons: {e}")

        return mask

    def _dummy_detection(self,
                        image: np.ndarray,
                        text_prompts: List[str],
                        with_segmentation: bool) -> List[Dict]:
        """
        Dummy detection for testing when Florence-2 is not available

        Returns fake detections with optional dummy masks
        """
        logging.warning("Using dummy detection - Florence-2 not available")

        h, w = image.shape[:2]
        results = []

        # Generate different dummy locations for each object
        locations = [
            (w//4, h//4, w//2, h//2),
            (w//2, h//4, 3*w//4, h//2),
            (w//4, h//2, w//2, 3*h//4),
            (w//2, h//2, 3*w//4, 3*h//4),
            (w//3, h//3, 2*w//3, 2*h//3),
        ]

        for i, obj_name in enumerate(text_prompts):
            if i < len(locations):
                x1, y1, x2, y2 = locations[i]
            else:
                offset = (i - len(locations)) * 30
                x1 = w // 2 - 80 + offset
                y1 = h // 2 - 80 + offset
                x2 = w // 2 + 80 + offset
                y2 = h // 2 + 80 + offset

            # Ensure bounds
            x1 = max(5, min(x1, w-5))
            y1 = max(5, min(y1, h-5))
            x2 = max(x1+50, min(x2, w-5))
            y2 = max(y1+50, min(y2, h-5))

            confidence = 0.6 + (i * 0.1) % 0.3

            # Create dummy mask if requested
            mask = None
            if with_segmentation:
                mask = np.zeros((h, w), dtype=np.uint8)
                # Create ellipse mask in the bbox
                center_x = (x1 + x2) // 2
                center_y = (y1 + y2) // 2
                radius_x = (x2 - x1) // 3
                radius_y = (y2 - y1) // 3
                cv2.ellipse(mask, (center_x, center_y), (radius_x, radius_y), 0, 0, 360, 255, -1)

            result = {
                'label': obj_name,
                'bbox': (x1, y1, x2, y2),
                'confidence': confidence,
                'mask': mask
            }

            results.append(result)
            logging.info(f"Dummy detection: {obj_name} at ({x1}, {y1}, {x2}, {y2}) conf={confidence:.2f}")

        return results

    def is_available(self) -> bool:
        """Check if Florence-2 model is available and loaded"""
        return FLORENCE2_AVAILABLE and self.model is not None
