"""Reading bags recorded before a message gained a trailing field (numpy-free; used by the bag readers on the PC and the robot).

ControlDebug gained `compute_us` (float64, last field) on 6 Nov 2026.  A bag recorded before that holds the shorter CDR
buffer, which the current type refuses ("invalid data size").  The field is the last one, so padding the buffer with zeros
decodes the old message exactly, with compute_us = 0 (= not measured, as the message definition says).
"""
from rclpy.serialization import deserialize_message

PAD = b'\0' * 16      # the trailing float64 plus up to 8 bytes of CDR alignment
PADDED_TYPES = {'erdem_treadmill_msgs/msg/ControlDebug'}


def deserialize(raw, msg_class, type_name):
    """deserialize_message, with the zero-padding fallback for the types in PADDED_TYPES."""
    try:
        return deserialize_message(raw, msg_class)
    except Exception:                    # noqa: BLE001 (rclpy raises a generic RMWError)
        if type_name not in PADDED_TYPES:
            raise
        return deserialize_message(raw + PAD, msg_class)
