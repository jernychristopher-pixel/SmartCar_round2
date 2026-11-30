"""Validate the public order contract without pretending to parse an order card."""

import math


def validate_order(value):
    """Return an error description, or None for a structurally valid order."""
    if not isinstance(value, dict):
        return 'order must be a JSON object'
    for field in ('order_id', 'target_item', 'target_building', 'target_floor'):
        if not isinstance(value.get(field), str) or not value[field].strip():
            return f'{field} must be a non-empty string'
    points = value.get('delivery_points')
    if not isinstance(points, list) or not points:
        return 'delivery_points must be a non-empty list'
    if any(not isinstance(point, str) or not point.strip() for point in points):
        return 'delivery_points entries must be non-empty strings'
    confidence = value.get('confidence')
    if isinstance(confidence, bool) or not isinstance(confidence, (int, float)):
        return 'confidence must be a finite number'
    if not math.isfinite(confidence):
        return 'confidence must be a finite number'
    return None
