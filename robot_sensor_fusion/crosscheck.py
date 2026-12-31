"""Check confirmed primary headings against a second, simultaneous source."""

from dataclasses import dataclass
from math import pi, radians, remainder, tau

from .core import _check_times, _finite
from .guard import Screen
from .recovery import Heading


@dataclass(frozen=True)
class Checked:
    kept: tuple[Heading, ...]
    vetoed_ns: tuple[int, ...]


def crosscheck(decisions: Screen, primary, secondary, *, limit_rad=radians(12)):
    """Veto confirmed readings with conflicting raw observations at the same instant.

    Both sensors must provide one measurement per stamp in the same frame.
    Do not silently reuse stale values or join to the next sample. The tolerance
    applies to raw angles. Only the calibrated primary observation goes to the
    filter, and a veto cannot feed back into the original confirmation history.
    """
    if not _finite(limit_rad) or not 0 < limit_rad <= pi:
        raise ValueError('limit_rad must be in (0, pi]')
    primary, secondary = tuple(primary), tuple(secondary)
    if not all(isinstance(h, Heading) for seq in (primary, secondary) for h in seq):
        raise ValueError('expected Heading observations')
    _check_times(primary, 'primary')
    if not len(primary) == len(secondary) == len(decisions.calibrated):
        raise ValueError('both sources and the temporal screen must cover the same stamps')

    kept, vetoed = [], []
    temporal = iter(decisions.kept)
    candidate = next(temporal, None)
    for raw, peer, corrected in zip(primary, secondary, decisions.calibrated, strict=True):
        if not raw.t_ns == peer.t_ns == corrected.t_ns:
            raise ValueError('expected simultaneous heading observations')
        if (corrected.std_rad != raw.std_rad
                or corrected.yaw_rad != remainder(raw.yaw_rad-decisions.bias_rad, tau)):
            raise ValueError('screen was built from a different primary stream')
        if candidate != corrected:
            continue
        if abs(remainder(raw.yaw_rad-peer.yaw_rad, tau)) > limit_rad:
            vetoed.append(raw.t_ns)
        else:
            kept.append(corrected)
        candidate = next(temporal, None)
    if candidate is not None:
        raise ValueError('invalid temporal decisions')
    return Checked(tuple(kept), tuple(vetoed))
