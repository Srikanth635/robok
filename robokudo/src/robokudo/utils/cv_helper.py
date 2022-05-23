def crop_image(image, xy: tuple, wh: tuple):
    # Based on https://stackoverflow.com/a/67799880

    (x, y) = xy
    (w, h) = wh
    crop = image[y:y + h, x:x + w]
    return crop
