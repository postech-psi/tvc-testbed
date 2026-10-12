"""A configured lateral moment response, independent of sensor-frame conversion."""

import math
from dataclasses import dataclass, field


IDENTITY = ((1.0, 0.0), (0.0, 1.0))


@dataclass(frozen=True)
class LateralMomentResponse:
    """Map nominal gimbal moments to estimated BODY moments, both in N*m.

    Rows are body x/y; columns are nominal geometric Mx/My. Identity preserves
    the ideal gimbal model. A measured matrix may describe unequal strength or
    nonorthogonal axes. It does not rotate sensor measurements, describe servo
    delay/resonance, or identify anything online. Do not insert an acceleration
    response here without first accounting for the inertia in both frames.

    The infinity-norm condition-number limit of 100 is a numerical guard against
    almost dependent axes, not evidence that any accepted map is safe to fly.
    All coefficients and the inverse must be finite. Scale-normalized arithmetic
    avoids determinant overflow when rejecting malformed configurations.
    """

    matrix: tuple = IDENTITY
    inverse: tuple = field(init=False, repr=False)
    condition_number: float = field(init=False)

    def __post_init__(self):
        try:
            matrix = tuple(tuple(float(value) for value in row) for row in self.matrix)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError("lateral moment response must be a finite invertible 2x2 matrix") from exc
        if (len(matrix) != 2 or any(len(row) != 2 for row in matrix)
                or any(not math.isfinite(value) for row in matrix for value in row)):
            raise ValueError("lateral moment response must be a finite invertible 2x2 matrix")
        scale = max(abs(value) for row in matrix for value in row)
        if scale == 0.0:
            raise ValueError("lateral moment response must be nonsingular")
        (a, b), (c, d) = tuple(tuple(value / scale for value in row) for row in matrix)
        determinant = a * d - b * c
        if determinant == 0.0:
            raise ValueError("lateral moment response must be nonsingular")
        adjugate = ((d, -b), (-c, a))
        condition = (max(abs(a) + abs(b), abs(c) + abs(d))
                     * max(sum(abs(value) for value in row) for row in adjugate)
                     / abs(determinant))
        if not math.isfinite(condition) or condition > 100.0:
            raise ValueError("lateral moment response condition number must be <= 100")
        inverse = tuple(tuple((value / determinant) / scale for value in row)
                        for row in adjugate)
        if any(not math.isfinite(value) for row in inverse for value in row):
            raise ValueError("lateral moment response inverse must be finite")
        object.__setattr__(self, "matrix", matrix)
        object.__setattr__(self, "inverse", inverse)
        object.__setattr__(self, "condition_number", condition)

    def apply(self, nominal_moment):
        """Nominal geometric lateral moment -> estimated body lateral moment."""
        x, y = nominal_moment
        return tuple(row[0] * x + row[1] * y for row in self.matrix)

    def solve(self, body_moment):
        """Desired body lateral moment -> nominal geometric allocator request."""
        x, y = body_moment
        return tuple(row[0] * x + row[1] * y for row in self.inverse)
