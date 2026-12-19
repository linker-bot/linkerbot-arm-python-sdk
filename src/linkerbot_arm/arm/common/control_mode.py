from enum import Enum, auto


class ControlMode(Enum):
    """Arm / joint control mode.

    ``PP``
        Profile Position (trapezoidal / S-curve inside the driver).
        H75: S-curve position mode 0x06.
    ``MIT``
        Operation-control / MIT impedance mode (``run_mode=0`` on A7 Lite
        extended-frame protocol). Host streams ``(p, v, kp, kd, t_ff)`` each
        cycle. Distinct from the separate MIT protocol (standard-frame
        protocol switch via comm type 25).
    ``CSP``
        Cyclic Synchronous Position (``run_mode=5``). Host streams
        ``loc_ref``; speed capped by ``limit_spd`` (``0x7017``).
        H75: ordinary position 0x03, without a drive-side profile.
    """

    PP = auto()
    MIT = auto()
    CSP = auto()
