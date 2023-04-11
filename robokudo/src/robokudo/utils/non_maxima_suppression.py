"""Implements Non-Maxima-Suppression (NMS).

Non-Maxima-Suppression (NMS) is a technique used to reduce the number of bounding boxes
in an image. It is used to remove redundant overlapping boxes that are likely to be
detections of the same object. This is done by selecting the box with the highest
confidence score and removing all other boxes that overlap with it more than a given
threshold. This process is repeated until there are no more boxes left.

Author: Lennart Heinbokel
Created on: 2023-02-02
"""
# pylint: disable=invalid-name


def _iou(box1, box2):
    """Calculates the intersection over union of two bounding boxes

    Args:
        box1: bounding box 1
        box2: bounding box 2

    Returns:
        intersection over union of the two bounding boxes
    """
    x11, y11, x12, y12 = box1
    x21, y21, x22, y22 = box2

    xA = max(x11, x21)
    yA = max(y11, y21)
    xB = min(x12, x22)
    yB = min(y12, y22)

    interArea = max(0, xB - xA + 1) * max(0, yB - yA + 1)

    box1Area = (x12 - x11 + 1) * (y12 - y11 + 1)
    box2Area = (x22 - x21 + 1) * (y22 - y21 + 1)

    iou = interArea / float(box1Area + box2Area - interArea)

    return iou


def non_max_suppression_(predictions, confidence_treshold=0.5, iou_threshold=0.4):
    """Performs non-maxima suppression (NMS) on inference results

    Args:
        predictions: list containing tuples of bounding boxes, class probabilities and class labels
        confidence_tresholdhold: confidence threshold for keeping bounding boxes
        iou_threshold: intersection over union threshold for indicating whether two boxes overlap

    Returns:
        list of non-max suppressed bounding boxes, class probabilities and class labels
    """
    predictions = [prediction for prediction in predictions if prediction[1] > confidence_treshold]

    if not predictions:
        return []

    predictions = sorted(predictions, key=lambda x: x[1], reverse=True)
    output = [predictions[0]]

    for prediction in predictions[1:]:
        for candidate in output:
            if _iou(candidate[0], prediction[0]) > iou_threshold:
                break
        else:
            output.append(prediction)

    return output


def class_based_nms(predictions, confidence_threshold=0.5, iou_threshold=0.4):
    """Performs non-maximum suppression (NMS) on inference results, filtering only
        overlapping boxes of the same class. This is done to avoid removing boxes of
        different classes that overlap with each other.

    Args:
        predictions: list containing tuples of bounding boxes, class probabilities and class labels
        confidence_threshold: confidence threshold for keeping bounding boxes
        iou_threshold: intersection over union threshold for indicating whether two boxes overlap

    Returns:
        list of non-maximum suppressed bounding boxes, class probabilities and class labels
    """
    predictions = [prediction for prediction in predictions if prediction[1] > confidence_threshold]

    if not predictions:
        return []

    predictions = sorted(predictions, key=lambda x: x[1], reverse=True)
    output = []

    # group predictions by class label
    class_labels = set(prediction[2] for prediction in predictions)
    for label in class_labels:
        class_predictions = [prediction for prediction in predictions if prediction[2] == label]

        # perform non-maximum suppression for each class separately
        while class_predictions:
            class_predictions = sorted(class_predictions, key=lambda x: x[1], reverse=True)
            candidate = class_predictions[0]
            output.append(candidate)
            class_predictions = class_predictions[1:]

            for prediction in class_predictions:
                if _iou(candidate[0], prediction[0]) > iou_threshold:
                    class_predictions.remove(prediction)

    return output
