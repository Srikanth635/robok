import cv2
import numpy as np
from scipy.spatial.distance import euclidean

from robokudo.types.annotation import BoundingBox3DAnnotation, Classification, ColorHistogram, SemanticColor
from robokudo.types.cv import Rect


class FeatureComparator:
    def __init__(self, weight: float):
        self.weight = weight

    def compute_similarity(self, query_value, obj_value) -> float:
        raise NotImplementedError("This method should be implemented by subclasses.")


class TranslationComparator(FeatureComparator):
    def __init__(self, weight: float, max_distance: float):
        super().__init__(weight)
        self.max_distance = max_distance

    def compute_similarity(self, query_value, obj_value) -> float:
        distance = euclidean(query_value, obj_value)
        return max(min(1.0 - (distance / self.max_distance), 1.0), 0.0)


class BboxComparator(FeatureComparator):
    def compute_similarity(self, query_value: BoundingBox3DAnnotation, obj_value: BoundingBox3DAnnotation) -> float:
        sorted_obj_size = np.sort([obj_value.x_length, obj_value.y_length, obj_value.z_length])
        sorted_query_size = np.sort([query_value.x_length, query_value.y_length, query_value.z_length])
        size_diff = np.abs(sorted_obj_size - sorted_query_size).sum()
        return 1.0 / (1.0 + size_diff)


class SizeComparator(FeatureComparator):
    def compute_similarity(self, query_value: list, obj_value: list) -> float:
        sorted_obj_size = np.sort(query_value)
        sorted_query_size = np.sort(obj_value)
        size_diff = np.abs(sorted_obj_size - sorted_query_size).sum()
        return 1.0 / (1.0 + size_diff)


class ClassnameComparator(FeatureComparator):
    def compute_similarity(self, query_value: Classification, obj_value: Classification) -> float:
        return 1.0 if query_value.classname == obj_value.classname else 0.0


class HistogramComparator(FeatureComparator):
    def compute_similarity(self, query_value: ColorHistogram, obj_value: ColorHistogram) -> float:
        return abs(cv2.compareHist(query_value.hist, obj_value.hist, cv2.HISTCMP_CORREL))


class SemanticColorComparator(FeatureComparator):
    def compute_similarity(self, query_value: SemanticColor, obj_value: SemanticColor) -> float:
        same_color = query_value.color == obj_value.color
        if not same_color:
            return 0.0
        return 1.0 - abs(query_value.ratio - obj_value.ratio)


class AdditionalDataComparator(FeatureComparator):
    def compute_similarity(self, query_value, obj_value) -> float:
        # Assuming simple equality check for additional data. Modify if needed.
        if isinstance(query_value, (int, float)) and isinstance(obj_value, (int, float)):
            return 1.0 / (1.0 + abs(query_value - obj_value))  # Normalize numerical difference
        return 1.0 if query_value == obj_value else 0.0


class RoiComparator(FeatureComparator):
    def compute_similarity(self, query_value: Rect, obj_value: Rect) -> float:
        """Computes the similarity of two Region of Interests by calculating their area overlap and returning it as a percentage."""
        rect1 = query_value
        rect1_xyxy = (rect1.pos.x, rect1.pos.y, rect1.pos.x + rect1.width, rect1.pos.y + rect1.height)

        rect2 = obj_value
        rect2_xyxy = (rect2.pos.x, rect2.pos.y, rect2.pos.x + rect2.width, rect2.pos.y + rect2.height)

        overlap_width = min(rect1_xyxy[2], rect2_xyxy[2]) - max(rect1_xyxy[0], rect2_xyxy[0])
        overlap_height = min(rect1_xyxy[3], rect2_xyxy[3]) - max(rect1_xyxy[1], rect2_xyxy[1])

        if overlap_width <= 0.0 or overlap_height <= 0.0:
            return 0.0

        overlap_area = overlap_width * overlap_height

        rect1_area = query_value.width * query_value.height
        rect2_area = obj_value.width * obj_value.height

        total_area = (rect1_area + rect2_area) - overlap_area
        return float(overlap_area / total_area)
