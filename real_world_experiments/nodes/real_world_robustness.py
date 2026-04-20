from pacSTL.robustness import (
    InFrontLeftRobustness,
    InFrontRightRobustness,
    InOrientationFrontRightRobustness,
    InOrientationFrontLeftRobustness,
    TimeHorizonRobustness,
    InRightRightRobustness,
    InRightLeftRobustness,
    InOrientationRightLeftRobustness,
    InOrientationRightRightRobustness,
    TCPARobustness,
    Robustness
)

from pacSTL.pacSTL_utils import PACSignalTemporalLogic, SignalTemporalLogic

from pacSTL.predicates import (
    S_DDOT_MAX,
    S_DDOT_MAX_DRILL,
    R_EGO,
    T_H,
    R_EGO_DRILL,
    S_DOT_MAX_DRILL,
    D_DOT_MAX_DRILL
)
import dataclasses


@dataclasses.dataclass
class AtomicInterval:
    FrontLeft: PACSignalTemporalLogic | SignalTemporalLogic = None
    FrontRight: PACSignalTemporalLogic | SignalTemporalLogic = None
    OriFrontLeft: PACSignalTemporalLogic | SignalTemporalLogic = None
    OriFrontRight: PACSignalTemporalLogic | SignalTemporalLogic = None
    RightLeft: PACSignalTemporalLogic | SignalTemporalLogic = None
    RightRight: PACSignalTemporalLogic | SignalTemporalLogic = None
    OriRightLeft: PACSignalTemporalLogic | SignalTemporalLogic = None
    OriRightRight: PACSignalTemporalLogic | SignalTemporalLogic = None
    Coll: PACSignalTemporalLogic | SignalTemporalLogic = None
    TCPA: SignalTemporalLogic = None