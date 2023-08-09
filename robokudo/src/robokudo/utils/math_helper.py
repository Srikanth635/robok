def intersection_point(P1, P2, t):
    """Calculate the intersection point based on t value."""
    x1, y1, z1 = P1
    x2, y2, z2 = P2
    x = x1 + t * (x2 - x1)
    y = y1 + t * (y2 - y1)
    z = z1 + t * (z2 - z1)
    return (x, y, z)


def distance(point1, point2):
    """Calculate the Euclidean distance between two points."""
    x1, y1, z1 = point1
    x2, y2, z2 = point2
    return ((x2 - x1) ** 2 + (y2 - y1) ** 2 + (z2 - z1) ** 2) ** 0.5


def intersecting_spheres(P1, P2, spheres):
    """Check where the first intersection between the line segment described by P1 and P2
    and the spheres in our parameters happens.

    spheres must be a list of triples (name, center, radius)

    Returns a list of tuples: (dist to P1, name, Center, radius, first_intersection_from_P1))
    """
    intersections = []

    for name, C, r in spheres:
        # Extract coordinates
        x1, y1, z1 = P1
        x2, y2, z2 = P2
        cx, cy, cz = C

        # Coefficients for the quadratic equation
        a = (x2 - x1) ** 2 + (y2 - y1) ** 2 + (z2 - z1) ** 2
        b = 2 * ((x2 - x1) * (x1 - cx) + (y2 - y1) * (y1 - cy) + (z2 - z1) * (z1 - cz))
        c = cx ** 2 + cy ** 2 + cz ** 2 + x1 ** 2 + y1 ** 2 + z1 ** 2 - 2 * (cx * x1 + cy * y1 + cz * z1) - r ** 2

        # Discriminant
        delta = b ** 2 - 4 * a * c

        if delta >= 0:
            # Check for valid t values
            t1 = (-b - delta ** 0.5) / (2 * a)
            t2 = (-b + delta ** 0.5) / (2 * a)

            # We are only interested in the first intersection, so we take the smaller t value (if it's valid)
            t = min(t1, t2) if (0 <= t1 <= 1) or (0 <= t2 <= 1) else None

            if t is not None:
                intersection = intersection_point(P1, P2, t)
                dist = distance(P1, intersection)
                intersections.append((dist, name, C, r, intersection))

    # Sort by distance
    intersections.sort(key=lambda x: x[0])

    return intersections


def does_line_intersect_sphere(P1, P2, C, r):
    # Extract coordinates
    x1, y1, z1 = P1
    x2, y2, z2 = P2
    cx, cy, cz = C

    # Coefficients for the quadratic equation
    a = (x2 - x1) ** 2 + (y2 - y1) ** 2 + (z2 - z1) ** 2
    b = 2 * ((x2 - x1) * (x1 - cx) + (y2 - y1) * (y1 - cy) + (z2 - z1) * (z1 - cz))
    c = cx ** 2 + cy ** 2 + cz ** 2 + x1 ** 2 + y1 ** 2 + z1 ** 2 - 2 * (cx * x1 + cy * y1 + cz * z1) - r ** 2

    # Discriminant
    delta = b ** 2 - 4 * a * c

    if delta < 0:
        # No intersection
        return False

    # Check for valid t values
    t1 = (-b - delta ** 0.5) / (2 * a)
    t2 = (-b + delta ** 0.5) / (2 * a)

    # If either of the t values are between 0 and 1, the segment intersects the sphere
    return (0 <= t1 <= 1) or (0 <= t2 <= 1)
