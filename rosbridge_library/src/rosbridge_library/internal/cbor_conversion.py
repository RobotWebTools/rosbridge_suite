from __future__ import annotations

import struct
from typing import TYPE_CHECKING, Any

from cbor2 import CBORTag

if TYPE_CHECKING:
    from rosbridge_library.internal.type_support import ROSMessage

LIST_TYPES = [list, tuple]
INT_TYPES = [
    "byte",
    "char",
    "int8",
    "uint8",
    "int16",
    "uint16",
    "int32",
    "uint32",
    "int64",
    "uint64",
]
OCTET_TYPES = ["octet"]
FLOAT_TYPES = ["float", "double"]
STRING_TYPES = ["string"]
BOOL_TYPES = ["boolean"]
TIME_TYPES = ["time", "duration"]
BOOL_ARRAY_TYPES = ["sequence<boolean>"]
STRING_ARRAY_TYPES = ["sequence<string>"]
OCTET_ARRAY_TYPES = ["sequence<octet>"]
BYTESTREAM_TYPES = ["sequence<uint8>", "sequence<char>"]

# Typed array tags according to <https://tools.ietf.org/html/draft-ietf-cbor-array-tags-00>
# Always encode to little-endian variant, for now.
TAGGED_ARRAY_FORMATS = {
    "sequence<uint16>": (69, "<{}H"),
    "sequence<uint32>": (70, "<{}I"),
    "sequence<uint64>": (71, "<{}Q"),
    "sequence<byte>": (72, "{}b"),
    "sequence<int8>": (72, "{}b"),
    "sequence<int16>": (77, "<{}h"),
    "sequence<int32>": (78, "<{}i"),
    "sequence<int64>": (79, "<{}q"),
    "sequence<float>": (85, "<{}f"),
    "sequence<double>": (86, "<{}d"),
}


def extract_cbor_values(msg: ROSMessage) -> dict[str, Any]:
    """
    Extract a dictionary of CBOR-friendly values from a ROS message.

    Primitive values will be casted to specific Python primitives.

    Typed arrays will be tagged and packed into byte arrays.
    """
    out: dict[str, Any] = {}
    for slot, slot_type in msg.get_fields_and_field_types().items():
        val = getattr(msg, slot)

        # string
        if slot_type in STRING_TYPES:
            out[slot] = str(val)

        # bool
        elif slot_type in BOOL_TYPES:
            out[slot] = bool(val)

        # integers
        elif slot_type in INT_TYPES:
            out[slot] = int(val)

        # byte, which rclpy stores as a bytes object of length 1
        elif slot_type in OCTET_TYPES:
            out[slot] = ord(val)

        # floats
        elif slot_type in FLOAT_TYPES:
            out[slot] = float(val)

        # time/duration
        elif slot_type in TIME_TYPES:
            out[slot] = {
                "sec": int(val.sec),
                "nanosec": int(val.nanosec),
            }

        # byte array
        elif slot_type in BYTESTREAM_TYPES:
            out[slot] = bytes(val)

        elif slot_type in OCTET_ARRAY_TYPES:
            out[slot] = b"".join(val)

        # bool array
        elif slot_type in BOOL_ARRAY_TYPES:
            out[slot] = [bool(i) for i in val]

        elif slot_type in STRING_ARRAY_TYPES:
            out[slot] = [str(i) for i in val]

        # fixed-size and bounded arrays of bool or byte
        elif type(val) in LIST_TYPES and all(isinstance(i, bool | bytes) for i in val):
            out[slot] = [ord(i) if isinstance(i, bytes) else i for i in val]

        # numeric arrays
        elif slot_type in TAGGED_ARRAY_FORMATS:
            tag, fmt = TAGGED_ARRAY_FORMATS[slot_type]
            fmt_to_length = fmt.format(len(val))
            packed = struct.pack(fmt_to_length, *val)
            out[slot] = CBORTag(tag=tag, value=packed)

        # fixed-size primitive arrays
        elif hasattr(val, "tolist"):
            out[slot] = val.tolist()

        # array of messages
        elif type(val) in LIST_TYPES:
            out[slot] = [extract_cbor_values(i) for i in val]

        # message
        else:
            out[slot] = extract_cbor_values(val)

    return out
