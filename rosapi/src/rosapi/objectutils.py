# Software License Agreement (BSD License)
#
# Copyright (c) 2012, Willow Garage, Inc.
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of Willow Garage, Inc. nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

from __future__ import annotations

import inspect
import logging
import re
from typing import Any, TypeVar

from rosbridge_library.internal import ros_loader
from rosbridge_library.internal.type_support import ROSMessage

from rosapi.stringify_field_types import stringify_field_types

logger = logging.getLogger(__name__)

# Keep track of atomic types and special types
atomics = [
    "bool",
    "boolean",
    "byte",
    "int8",
    "uint8",
    "int16",
    "uint16",
    "int32",
    "uint32",
    "int64",
    "uint64",
    "float",
    "float32",
    "float64",
    "double",
    "string",
    "wstring",
    "octet",
]
specials = ["time", "duration"]

# `sequence<T>` / `sequence<T, N>`, where T may itself be bounded.
_SEQUENCE = re.compile(r"^sequence<(?P<inner>.+?)(?:,\s*\d+)?>$")
# `string<N>` / `wstring<N>`.
_BOUNDED_STRING = re.compile(r"^(?P<kind>w?string)<\d+>$")


def get_typedef(type_name: str) -> dict | None:
    """
    Get the typedef for a message type.

    A typedef is a dict containing the following fields:
        - string type
        - string[] fieldnames
        - string[] fieldtypes
        - int[] fieldarraylen
        - string[] examples
        - string[] constnames
        - string[] constvalues

    get_typedef will return a typedef dict for the specified message type.
    """
    # Check if the type string indicates a sequence (array) type
    if match := _SEQUENCE.match(type_name):
        # Extract the inner type and continue processing
        type_name = match.group("inner")
    type_name = _strip_bound(type_name)

    if type_name in atomics:
        # Atomics don't get a typedef
        return None

    if type_name in specials:
        # Specials get their type def mocked up
        return _get_special_typedef(type_name)

    # Fetch an instance and return its typedef
    try:
        instance = ros_loader.get_message_instance(type_name)
        return _get_typedef(instance)
    except (
        ros_loader.InvalidModuleException,
        ros_loader.InvalidClassException,
        ros_loader.InvalidTypeStringException,
    ) as e:
        logger.error("An error occurred trying to get the type definition for %s: %s", type_name, e)
        return None


def get_service_request_typedef(servicetype: str) -> dict | None:
    """Return a typedef dict for the service request class for the specified service type."""
    try:
        instance = ros_loader.get_service_request_instance(servicetype)
        return _get_typedef(instance)
    except (
        ros_loader.InvalidModuleException,
        ros_loader.InvalidClassException,
        ros_loader.InvalidTypeStringException,
    ) as e:
        logger.error(
            "An error occurred trying to get the type definition for %s: %s",
            servicetype,
            e,
        )
        return None


def get_service_response_typedef(servicetype: str) -> dict | None:
    """Return a typedef dict for the service response class for the specified service type."""
    try:
        instance = ros_loader.get_service_response_instance(servicetype)
        return _get_typedef(instance)
    except (
        ros_loader.InvalidModuleException,
        ros_loader.InvalidClassException,
        ros_loader.InvalidTypeStringException,
    ) as e:
        logger.error(
            "An error occurred trying to get the type definition for %s: %s",
            servicetype,
            e,
        )
        return None


def get_typedef_recursive(type_name: str) -> list[dict]:
    """Return a list of typedef dicts for this type and all contained type fields."""
    # Just go straight into the recursive method
    return _get_typedefs_recursive(type_name, [])


def get_service_request_typedef_recursive(servicetype: str) -> list[dict]:
    """Return a list of typedef dicts for this type and all contained type fields."""
    try:
        instance = ros_loader.get_service_request_instance(servicetype)
    except (
        ros_loader.InvalidModuleException,
        ros_loader.InvalidClassException,
        ros_loader.InvalidTypeStringException,
    ) as e:
        logger.error(
            "An error occurred trying to get the type definition for %s: %s",
            servicetype,
            e,
        )
        return []
    typedef = _get_typedef(instance)
    return _get_subtypedefs_recursive(typedef, [])


def get_service_response_typedef_recursive(servicetype: str) -> list[dict]:
    """Return a list of typedef dicts for this type and all contained type fields."""
    try:
        instance = ros_loader.get_service_response_instance(servicetype)
    except (
        ros_loader.InvalidModuleException,
        ros_loader.InvalidClassException,
        ros_loader.InvalidTypeStringException,
    ) as e:
        logger.error(
            "An error occurred trying to get the type definition for %s: %s",
            servicetype,
            e,
        )
        return []
    typedef = _get_typedef(instance)
    return _get_subtypedefs_recursive(typedef, [])


def get_action_goal_typedef_recursive(actiontype: str) -> list[dict]:
    """Return a list of typedef dicts for this type and all contained type fields."""
    try:
        instance = ros_loader.get_action_goal_instance(actiontype)
    except (
        ros_loader.InvalidModuleException,
        ros_loader.InvalidClassException,
        ros_loader.InvalidTypeStringException,
    ) as e:
        logger.error(
            "An error occurred trying to get the type definition for %s: %s",
            actiontype,
            e,
        )
        return []
    typedef = _get_typedef(instance)
    return _get_subtypedefs_recursive(typedef, [])


def get_action_result_typedef_recursive(actiontype: str) -> list[dict]:
    """Return a list of typedef dicts for this type and all contained type fields."""
    try:
        instance = ros_loader.get_action_result_instance(actiontype)
    except (
        ros_loader.InvalidModuleException,
        ros_loader.InvalidClassException,
        ros_loader.InvalidTypeStringException,
    ) as e:
        logger.error(
            "An error occurred trying to get the type definition for %s: %s",
            actiontype,
            e,
        )
        return []
    typedef = _get_typedef(instance)
    return _get_subtypedefs_recursive(typedef, [])


def get_action_feedback_typedef_recursive(actiontype: str) -> list[dict]:
    """Return a list of typedef dicts for this type and all contained type fields."""
    try:
        instance = ros_loader.get_action_feedback_instance(actiontype)
    except (
        ros_loader.InvalidModuleException,
        ros_loader.InvalidClassException,
        ros_loader.InvalidTypeStringException,
    ) as e:
        logger.error(
            "An error occurred trying to get the type definition for %s: %s",
            actiontype,
            e,
        )
        return []
    typedef = _get_typedef(instance)
    return _get_subtypedefs_recursive(typedef, [])


def get_typedef_full_text(ty: str) -> str:
    """Return the full text (similar to `gendeps --cat`) for the specified message type."""
    try:
        return stringify_field_types(ty)
    except Exception as e:
        return f"# failed to get full definition text for {ty}: {e!s}"


def _get_typedef(instance: ROSMessage) -> dict | None:
    """Get a typedef dict for the specified instance."""
    if _valid_instance(instance):
        fieldnames, fieldtypes, fieldarraylen, examples = _handle_array_information(instance)
        constnames, constvalues = _handle_constant_information(instance)
        return _build_typedef_dictionary(
            instance, fieldnames, fieldtypes, fieldarraylen, examples, constnames, constvalues
        )
    return None


def _valid_instance(instance: ROSMessage) -> bool:
    """
    Check if instance is valid.

    A valid instance is not None, has __slots__ and _fields_and_field_types attributes.
    """
    return not (
        instance is None
        or not hasattr(instance, "__slots__")
        or not hasattr(instance, "_fields_and_field_types")
    )


def _handle_array_information(
    instance: ROSMessage,
) -> tuple[list[str], list[str], list[int], list[str]]:
    """
    Handle extraction of array information.

    Handles extraction of field names, types, lengths and examples.
    """
    fieldnames = []
    fieldtypes = []
    fieldarraylen = []
    examples = []
    slot: str
    for slot in instance.__slots__:
        key = slot.removeprefix("_")
        if key not in instance._fields_and_field_types:
            continue

        fieldnames.append(key)
        field_type, arraylen = _handle_type_and_array_len(instance, slot)
        fieldarraylen.append(arraylen)

        value = getattr(instance, slot)
        fieldtypes.append(_type_name(field_type, value))
        examples.append(str(_handle_example(arraylen, field_type, value)))

    return fieldnames, fieldtypes, fieldarraylen, examples


def _strip_bound(field_type: str) -> str:
    """
    Drop the size bound from a bounded string type.

    IDL spells a bounded string as `string<N>` (`wstring<N>` for the wide
    variant). The bound says nothing about the type itself, and everything
    downstream - `atomics`, `ros_loader` - only knows the plain name.
    """
    match = _BOUNDED_STRING.match(field_type)
    return match.group("kind") if match else field_type


def _handle_type_and_array_len(instance: ROSMessage, name: str) -> tuple[str, int]:
    """Extract field type and determine its length if it's an array."""
    # Get original field type using instance's _fields_and_field_types property
    field_type = instance._fields_and_field_types[name[1:]]

    # Initialize arraylen
    arraylen = -1

    # If field_type is a sequence, update the `field_type` variable. A sequence
    # can carry an upper bound (`sequence<T, N>`) that is not part of the inner
    # type, and the inner type can itself be bounded (`sequence<string<255>>`),
    # so neither is matched by `[^<]+`.
    if match := _SEQUENCE.match(field_type):
        # Extract the inner type and continue processing
        field_type = match.group("inner")
        arraylen = 0
    elif field_type[-1:] == "]":
        if field_type[-2:-1] == "[":
            arraylen = 0
            field_type = field_type[:-2]
        else:
            split = field_type.find("[")
            arraylen = int(field_type[split + 1 : -1])
            field_type = field_type[:split]

    return _strip_bound(field_type), arraylen


T = TypeVar("T")


def _handle_example(arraylen: int, field_type: str, field_instance: T) -> T | list | dict:
    """Determine the example of a field instance, whether it's an array or atomic type."""
    if arraylen >= 0:
        return []
    if field_type not in atomics:
        return {}
    return field_instance


def _handle_constant_information(instance: ROSMessage) -> tuple[list[str], list[str]]:
    """Handle extraction of constants information including constant names and values."""
    constnames = []
    constvalues = []
    attributes = inspect.getmembers(instance)
    for attribute in attributes:
        if (
            attribute[0] not in instance.__slots__
            and not attribute[0].startswith("_")
            and not inspect.isroutine(attribute[1])
        ):
            constnames.append(str(attribute[0]))
            constvalues.append(str(attribute[1]))
    return constnames, constvalues


def _build_typedef_dictionary(
    instance: ROSMessage,
    fieldnames: list[str],
    fieldtypes: list[str],
    fieldarraylen: list[int],
    examples: list[str],
    constnames: list[str],
    constvalues: list[str],
) -> dict[str, Any]:
    """Build the typedef dictionary from multiple inputs collected from instance."""
    return {
        "type": _type_name_from_instance(instance),
        "fieldnames": fieldnames,
        "fieldtypes": fieldtypes,
        "fieldarraylen": fieldarraylen,
        "examples": examples,
        "constnames": constnames,
        "constvalues": constvalues,
    }


def _get_special_typedef(type_name: str) -> dict[str, Any] | None:
    example = None
    if type_name in {"time", "duration"}:
        example = {
            "type": type_name,
            "fieldnames": ["secs", "nsecs"],
            "fieldtypes": ["int32", "int32"],
            "fieldarraylen": [-1, -1],
            "examples": ["0", "0"],
            "constnames": [],
            "constvalues": [],
        }
    return example


def _get_typedefs_recursive(type_name: str, typesseen: list[str]) -> list[dict[str, str]]:
    """Return the type def for this type as well as the type defs for any fields within the type."""
    if type_name in typesseen:
        # Don't put a type if it's already been seen
        return []

    # Note that we have now seen this type
    typesseen.append(type_name)

    # Get the typedef for this type and make sure it's not None
    typedef = get_typedef(type_name)

    return _get_subtypedefs_recursive(typedef, typesseen)


def _get_subtypedefs_recursive(
    typedef: dict[str, str] | None, typesseen: list[str]
) -> list[dict[str, str]]:
    if typedef is None:
        return []

    # Create the list of subtypes and get the typedefs for fields
    typedefs = [typedef]
    for fieldtype in typedef["fieldtypes"]:
        typedefs = typedefs + _get_typedefs_recursive(fieldtype, typesseen)

    return typedefs


def _type_name(type_name: str, instance: object) -> str:
    """Get the fully qualified type name for a given type and instance."""
    # The fully qualified type of atomic and special types is just their original name
    if type_name in atomics or type_name in specials:
        return type_name

    # If the instance is not a message, we can get no more information from it.
    # Luckily, the 'type' field for those is already the full type. Sequences
    # reach us as list, array.array or bytes depending on the element type, and
    # primitives as plain Python values, so this cannot assert on being a
    # message: rosapi_node runs a bare rclpy.spin(), so an AssertionError here
    # takes the whole node down and with it every /rosapi/* service.
    if not isinstance(instance, ROSMessage):
        return type_name

    # Otherwise, the type will come from the module and class name of the instance
    return _type_name_from_instance(instance)


def _type_name_from_instance(instance: ROSMessage) -> str:
    mod = instance.__module__
    return mod[0 : mod.find(".")] + "/" + instance.__class__.__name__
