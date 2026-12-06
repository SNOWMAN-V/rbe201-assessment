"""Map vehicle-side drive commands to the team's motor channels."""


def wheel_channels(left_command, right_command):
    """Map forward-positive requests to M1 (RR), M2 (FR), M3 (RL), M4 (FL)."""
    return (-right_command, -right_command, -left_command, -left_command)
