import numpy as np

from robokudo.utils.transform import get_rotation_matrix_from_q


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
    """
    Check where the first intersection between the line segment described by P1 and P2
    and the spheres in our parameters happens.

    Spheres must be a list of triples (name, center, radius)

    :param P1: Start point of the line segment (x, y, z).
    :param P2: End point of the line segment (x, y, z).
    :param spheres: List of tuples (name, center, radius) where center is a tuple (x, y, z).

    :return: List of tuples (dist to P1, name, center, radius, first_intersection_from_P1).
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


def compute_direction_vector_angle(direction_vector: np.ndarray,
                                     floor: np.ndarray = np.array([0, 1, 0], dtype=float)) -> float:
    """
    Computes the angle of a direction vector in degrees relative to the floor.
    The angle is computed as the arctangent of the y and x components of the vector.
    :param direction_vector: A 3D vector (numpy array) representing the direction.
    :param floor: A 3D vector (numpy array) representing the floor normal. Default is (0, 1, 0).
    :return: Angle in degrees.
    """

    if np.allclose(direction_vector, 0):
        raise ValueError("Direction vector is zero.")
    normalized_floor = floor / np.linalg.norm(floor)

    vertical = np.dot(direction_vector, normalized_floor)
    horizontal = np.linalg.norm(direction_vector - vertical * normalized_floor)

    ang = np.degrees(np.arctan2(vertical, horizontal))  # (-90..90)
    return ang

def intersecting_cuboids(P1, P2, cuboids):
    """
    Check where the first intersection between the line segment described by P1 and P2
    and the cuboids in our parameters happens. The intersection problem is solved using the slab method (see
    https://en.wikipedia.org/wiki/Slab_method).

    Cuboids must be a list of tuples (name, position, orientation, size)

    :param P1: Start point of the line segment (x, y, z).
    :param P2: End point of the line segment (x, y, z).
    :param cuboids: List of tuples (name, position, orientation, size) where position is a tuple (x, y, z),
                     orientation is a tuple (x, y, z, w) representing a quaternion, and size is a tuple (width, height, depth).

    :return: List of tuples (dist to P1, name, cuboid_min, cuboid_max, first_intersection_from_P1).
    """
    intersections = []
    P1 = np.array(P1, dtype=float)
    P2 = np.array(P2, dtype=float)

    for name, cuboid_position, cuboid_orientation, cuboid_size in cuboids:
        cuboid_position = np.array(cuboid_position, dtype=float)
        cuboid_size = np.array(cuboid_size, dtype=float)
        half_size = cuboid_size / 2

        # Convert quaternion to rotation matrix
        quat = np.array(cuboid_orientation, dtype=float)
        rot = get_rotation_matrix_from_q(quat)  # x, y, z, w
        # inverse of a rotation matrix = transpose
        rot_inv = rot.T

        # Transform P1 and P2 into cuboid local space
        # This helps, because we dont need to transform the cuboid based on its orientation, but only the line segment
        P1_local = rot_inv @ (P1 - cuboid_position)
        P2_local = rot_inv @ (P2 - cuboid_position)
        direction_local = P2_local - P1_local

        # avoid division by zero
        dir_eps = np.where(direction_local == 0, 1e-12, direction_local)
        # Calculate t values for intersection with the slabs defined by the cuboid
        t_min = (-half_size - P1_local) / dir_eps
        t_max = (half_size - P1_local) / dir_eps

        # Ensure t_min and t_max are ordered correctly. t1 and t2 are the entry and exit points of the line segment
        t1 = np.minimum(t_min, t_max)
        t2 = np.maximum(t_min, t_max)

        t_enter = np.max(t1)
        t_exit = np.min(t2)

        # Check if the line segment intersects the cuboid
        # We check if the entry point is before the exit point. If so, we have an intersection.
        if t_enter <= t_exit and 0 <= t_enter <= 1:
            intersection_local = intersection_point(P1_local, P2_local, t_enter)
            intersection_world = rot @ intersection_local + cuboid_position
            dist = distance(P1, intersection_world)

            # Compute world-space AABB bounds for output
            # Useful for output annotator struct visualization
            corners_local = np.array([
                [-1, -1, -1],
                [ 1,  1,  1]
            ]) * half_size
            corners_world = (rot @ corners_local.T).T + cuboid_position
            cuboid_min = np.min(corners_world, axis=0)
            cuboid_max = np.max(corners_world, axis=0)

            intersections.append((dist, name, cuboid_min, cuboid_max, intersection_world))

    intersections.sort(key=lambda x: x[0])
    return intersections

