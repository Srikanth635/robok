"""3D geometry math utilities for RoboKudo.

This module provides utilities for 3D geometric calculations.

:module: math_helper
:synopsis: 3D geometric calculations and utilities
:moduleauthor: RoboKudo Team

:Dependencies:
    None
"""


def intersection_point(P1, P2, t):
    """Calculate point along line segment using parameter t.

    :param P1: Start point (x,y,z)
    :type P1: tuple
    :param P2: End point (x,y,z)
    :type P2: tuple
    :param t: Interpolation parameter [0,1]
    :type t: float
    :return: Interpolated point (x,y,z)
    :rtype: tuple

    :Example:

    .. code-block:: python

        P1 = (0, 0, 0)
        P2 = (1, 1, 1)
        mid = intersection_point(P1, P2, 0.5)  # Returns (0.5, 0.5, 0.5)

    .. note::
        Uses linear interpolation: P = P1 + t*(P2 - P1)
    """
    x1, y1, z1 = P1
    x2, y2, z2 = P2
    x = x1 + t * (x2 - x1)
    y = y1 + t * (y2 - y1)
    z = z1 + t * (z2 - z1)
    return (x, y, z)


def distance(point1, point2):
    """Calculate Euclidean distance between two 3D points.

    :param point1: First point (x,y,z)
    :type point1: tuple
    :param point2: Second point (x,y,z)
    :type point2: tuple
    :return: Euclidean distance
    :rtype: float

    :Example:

    .. code-block:: python

        p1 = (0, 0, 0)
        p2 = (1, 1, 1)
        d = distance(p1, p2)  # Returns sqrt(3)
    """
    x1, y1, z1 = point1
    x2, y2, z2 = point2
    return ((x2 - x1) ** 2 + (y2 - y1) ** 2 + (z2 - z1) ** 2) ** 0.5


def intersecting_spheres(P1, P2, spheres):
    """Find intersections between line segment and multiple spheres.

    :param P1: Line segment start point (x,y,z)
    :type P1: tuple
    :param P2: Line segment end point (x,y,z)
    :type P2: tuple
    :param spheres: List of spheres, each as (name, center, radius)
    :type spheres: list
    :return: Sorted list of (distance, name, center, radius, intersection)
    :rtype: list

    :Example:

    .. code-block:: python

        P1 = (0, 0, 0)
        P2 = (1, 1, 1)
        spheres = [
            ("sphere1", (0.5, 0.5, 0.5), 0.1),
            ("sphere2", (0.7, 0.7, 0.7), 0.1)
        ]
        intersections = intersecting_spheres(P1, P2, spheres)

    .. note::
        Returns intersections sorted by distance from P1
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
    """Test if line segment intersects sphere.

    :param P1: Line segment start point (x,y,z)
    :type P1: tuple
    :param P2: Line segment end point (x,y,z)
    :type P2: tuple
    :param C: Sphere center point (x,y,z)
    :type C: tuple
    :param r: Sphere radius
    :type r: float
    :return: True if line segment intersects sphere
    :rtype: bool

    :Example:

    .. code-block:: python

        P1 = (0, 0, 0)
        P2 = (1, 1, 1)
        C = (0.5, 0.5, 0.5)
        r = 0.1
        intersects = does_line_intersect_sphere(P1, P2, C, r)

    .. note::
        Uses quadratic equation to find intersection points
    """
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
