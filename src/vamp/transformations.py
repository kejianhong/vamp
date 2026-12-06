# transformations.py

# Copyright (c) 2006, Christoph Gohlke
# Copyright (c) 2006-2009, The Regents of the University of California
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# * Redistributions of source code must retain the above copyright
#   notice, this list of conditions and the following disclaimer.
# * Redistributions in binary form must reproduce the above copyright
#   notice, this list of conditions and the following disclaimer in the
#   documentation and/or other materials provided with the distribution.
# * Neither the name of the copyright holders nor the names of any
#   contributors may be used to endorse or promote products derived
#   from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Typed subset of Christoph Gohlke's ``transformations.py``.

Only the helpers used by VAMP are retained: translation and quaternion
conversions, Euler extraction, and matrix concatenation.
"""

from __future__ import annotations

import math
from typing import Dict, List, Sequence, Tuple, Union

import numpy as np
from numpy.typing import ArrayLike, NDArray

FloatArray = NDArray[np.float64]
AxisTuple = Tuple[int, int, int, int]
Axes = Union[str, AxisTuple]

__docformat__ = "restructuredtext en"

# epsilon for testing whether a number is close to zero
_EPS: float = float(np.finfo(float).eps) * 4.0

# axis sequences for Euler angles
_NEXT_AXIS: List[int] = [1, 2, 0, 1]

# map axes strings to/from tuples of inner axis, parity, repetition, frame
_AXES2TUPLE: Dict[str, AxisTuple] = {
    "sxyz": (0, 0, 0, 0),
    "sxyx": (0, 0, 1, 0),
    "sxzy": (0, 1, 0, 0),
    "sxzx": (0, 1, 1, 0),
    "syzx": (1, 0, 0, 0),
    "syzy": (1, 0, 1, 0),
    "syxz": (1, 1, 0, 0),
    "syxy": (1, 1, 1, 0),
    "szxy": (2, 0, 0, 0),
    "szxz": (2, 0, 1, 0),
    "szyx": (2, 1, 0, 0),
    "szyz": (2, 1, 1, 0),
    "rzyx": (0, 0, 0, 1),
    "rxyx": (0, 0, 1, 1),
    "ryzx": (0, 1, 0, 1),
    "rxzx": (0, 1, 1, 1),
    "rxzy": (1, 0, 0, 1),
    "ryzy": (1, 0, 1, 1),
    "rzxy": (1, 1, 0, 1),
    "ryxy": (1, 1, 1, 1),
    "ryxz": (2, 0, 0, 1),
    "rzxz": (2, 0, 1, 1),
    "rxyz": (2, 1, 0, 1),
    "rzyz": (2, 1, 1, 1),
}

_TUPLE2AXES: Dict[AxisTuple, str] = {v: k for k, v in _AXES2TUPLE.items()}

__all__ = [
    "concatenate_matrices",
    "euler_from_matrix",
    "euler_from_quaternion",
    "identity_matrix",
    "quaternion_from_matrix",
    "quaternion_matrix",
    "translation_from_matrix",
    "translation_matrix",
]


def identity_matrix() -> FloatArray:
    """Return the 4x4 identity matrix."""
    return np.asarray(np.identity(4, dtype=np.float64), dtype=np.float64)


def translation_matrix(direction: Sequence[float]) -> FloatArray:
    """Return a 4x4 matrix translating by ``direction``."""
    M = np.asarray(np.identity(4), dtype=np.float64)
    M[:3, 3] = np.asarray(direction, dtype=np.float64)[:3]
    return M


def translation_from_matrix(matrix: ArrayLike) -> FloatArray:
    """Return the translation vector of a 4x4 transformation matrix."""
    return np.asarray(np.asarray(matrix, dtype=np.float64)[:3, 3]).copy()


def euler_from_matrix(matrix: ArrayLike, axes: Axes = "sxyz") -> Tuple[float, float, float]:
    """Return Euler angles from a rotation matrix for the given axis sequence."""
    if isinstance(axes, str):
        firstaxis, parity, repetition, frame = _AXES2TUPLE[axes.lower()]
    else:
        _ = _TUPLE2AXES[axes]
        firstaxis, parity, repetition, frame = axes

    i = firstaxis
    j = _NEXT_AXIS[i + parity]
    k = _NEXT_AXIS[i - parity + 1]

    M = np.asarray(matrix, dtype=np.float64)[:3, :3]
    if repetition:
        sy = math.sqrt(M[i, j] * M[i, j] + M[i, k] * M[i, k])
        if sy > _EPS:
            ax = math.atan2(M[i, j], M[i, k])
            ay = math.atan2(sy, M[i, i])
            az = math.atan2(M[j, i], -M[k, i])
        else:
            ax = math.atan2(-M[j, k], M[j, j])
            ay = math.atan2(sy, M[i, i])
            az = 0.0
    else:
        cy = math.sqrt(M[i, i] * M[i, i] + M[j, i] * M[j, i])
        if cy > _EPS:
            ax = math.atan2(M[k, j], M[k, k])
            ay = math.atan2(-M[k, i], cy)
            az = math.atan2(M[j, i], M[i, i])
        else:
            ax = math.atan2(-M[j, k], M[j, j])
            ay = math.atan2(-M[k, i], cy)
            az = 0.0

    if parity:
        ax, ay, az = -ax, -ay, -az
    if frame:
        ax, az = az, ax
    return ax, ay, az


def euler_from_quaternion(quaternion: Sequence[float], axes: Axes = "sxyz") -> Tuple[float, float, float]:
    """Return Euler angles from a quaternion for the given axis sequence."""
    return euler_from_matrix(quaternion_matrix(quaternion), axes)


def quaternion_matrix(quaternion: Sequence[float]) -> FloatArray:
    """Return a homogeneous rotation matrix from a quaternion."""
    q = np.asarray(quaternion[:4], dtype=np.float64)
    nq = float(np.dot(q, q))
    if nq < _EPS:
        return np.asarray(np.identity(4), dtype=np.float64)
    q *= math.sqrt(2.0 / nq)
    q = np.asarray(np.outer(q, q), dtype=np.float64)
    return np.asarray(
        (
            (1.0 - q[1, 1] - q[2, 2], q[0, 1] - q[2, 3], q[0, 2] + q[1, 3], 0.0),
            (q[0, 1] + q[2, 3], 1.0 - q[0, 0] - q[2, 2], q[1, 2] - q[0, 3], 0.0),
            (q[0, 2] - q[1, 3], q[1, 2] + q[0, 3], 1.0 - q[0, 0] - q[1, 1], 0.0),
            (0.0, 0.0, 0.0, 1.0),
        ),
        dtype=np.float64,
    )


def quaternion_from_matrix(matrix: ArrayLike) -> FloatArray:
    """Return the quaternion of a rotation matrix."""
    q = np.empty((4,), dtype=np.float64)
    M = np.asarray(matrix, dtype=np.float64)[:4, :4]
    t = float(np.trace(M))
    if t > M[3, 3]:
        q[3] = t
        q[2] = M[1, 0] - M[0, 1]
        q[1] = M[0, 2] - M[2, 0]
        q[0] = M[2, 1] - M[1, 2]
    else:
        i, j, k = 0, 1, 2
        if M[1, 1] > M[0, 0]:
            i, j, k = 1, 2, 0
        if M[2, 2] > M[i, i]:
            i, j, k = 2, 0, 1
        t = M[i, i] - (M[j, j] + M[k, k]) + M[3, 3]
        q[i] = t
        q[j] = M[i, j] + M[j, i]
        q[k] = M[k, i] + M[i, k]
        q[3] = M[k, j] - M[j, k]
    q *= 0.5 / math.sqrt(t * M[3, 3])
    return q


def concatenate_matrices(*matrices: ArrayLike) -> FloatArray:
    """Return the concatenation of a series of 4x4 transformation matrices."""
    result = np.asarray(np.identity(4), dtype=np.float64)
    for matrix in matrices:
        result = np.asarray(np.dot(result, matrix), dtype=np.float64)
    return result
