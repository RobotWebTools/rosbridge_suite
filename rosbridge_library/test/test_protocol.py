from __future__ import annotations

import json
import unittest
from typing import Any
from unittest import mock

from rosbridge_library.protocol import Protocol


class TestProtocolSend(unittest.TestCase):
    """Tests for the fragmentation of large messages in Protocol.send()."""

    def setUp(self) -> None:
        self.proto = Protocol("test_client", mock.Mock())
        self.proto.fragment_size = 10
        self.sent: list[bytes | str] = []
        self.proto.outgoing = (  # type: ignore[method-assign]
            lambda message, compression="none": self.sent.append(message)  # noqa: ARG005
        )

    def test_large_json_message_is_fragmented(self) -> None:
        message = {"op": "test", "data": "a" * 20}
        self.proto.send(message)

        fragments = [json.loads(m) for m in self.sent]
        self.assertGreater(len(fragments), 1)
        self.assertTrue(all(f["op"] == "fragment" for f in fragments))
        self.assertEqual(json.loads("".join(f["data"] for f in fragments)), message)

    def test_large_binary_message_is_sent_whole(self) -> None:
        for compression in ("cbor", "cbor-raw"):
            self.sent.clear()
            self.proto.send(b"a" * 20, compression=compression)
            self.assertEqual(self.sent, [b"a" * 20])


class TestProtocolIncoming(unittest.TestCase):
    """Tests for the buffering of partial/multiple/broken JSON in Protocol.incoming()."""

    def setUp(self) -> None:
        self.node = mock.Mock()
        self.proto = Protocol("test_client", self.node)
        self.received: list[dict[str, Any]] = []
        self.proto.operations["test"] = self.received.append
        self.proto.operations["outer"] = self.received.append
        self.proto.operations["inner"] = self.received.append

    def test_single_message(self) -> None:
        self.proto.incoming('{"op": "test", "n": 1}')

        self.assertEqual(self.received, [{"op": "test", "n": 1}])
        self.assertEqual(self.proto.buffer, "")

    def test_message_split_across_calls(self) -> None:
        self.proto.incoming('{"op": "test", "n"')
        self.assertEqual(self.received, [])

        self.proto.incoming(": 1}")

        self.assertEqual(self.received, [{"op": "test", "n": 1}])
        self.assertEqual(self.proto.buffer, "")

    def test_multiple_messages_in_one_call(self) -> None:
        self.proto.incoming('{"op": "test", "n": 1}{"op": "test", "n": 2}')

        self.assertEqual(self.received, [{"op": "test", "n": 1}, {"op": "test", "n": 2}])
        self.assertEqual(self.proto.buffer, "")

    def test_complete_message_followed_by_partial_one(self) -> None:
        self.proto.incoming('{"op": "test", "n": 1}{"op": "test", "n"')
        self.assertEqual(self.received, [{"op": "test", "n": 1}])

        self.proto.incoming(": 2}")

        self.assertEqual(self.received, [{"op": "test", "n": 1}, {"op": "test", "n": 2}])
        self.assertEqual(self.proto.buffer, "")

    def test_leading_garbage_is_dropped(self) -> None:
        self.proto.incoming('garbage{"op": "test", "n": 1}')

        self.assertEqual(self.received, [{"op": "test", "n": 1}])
        self.assertEqual(self.proto.buffer, "")

    def test_nested_object_inside_message(self) -> None:
        self.proto.incoming('{"op": "test", "data": {"a": [1, 2, {"b": "}"}]}}')

        self.assertEqual(self.received, [{"op": "test", "data": {"a": [1, 2, {"b": "}"}]}}])
        self.assertEqual(self.proto.buffer, "")

    def test_objects_without_op_are_skipped(self) -> None:
        self.proto.incoming('{"n": 1}{"op": "test", "n": 2}')

        self.assertEqual(self.received, [{"op": "test", "n": 2}])

    def test_nested_object_with_op_in_incomplete_message(self) -> None:
        # The inner object is complete, but it belongs to the outer one, which is not.
        self.proto.incoming('{"op": "outer", "data": {"op": "inner"}')
        self.assertEqual(self.received, [])

        self.proto.incoming("}")

        self.assertEqual(self.received, [{"op": "outer", "data": {"op": "inner"}}])
        self.assertEqual(self.proto.buffer, "")

    def test_braces_and_quotes_inside_strings(self) -> None:
        self.proto.incoming('{"op": "test", "s": "}{\\"}\\\\"}')

        self.assertEqual(self.received, [{"op": "test", "s": '}{"}\\'}])
        self.assertEqual(self.proto.buffer, "")

    def test_escape_split_across_calls(self) -> None:
        # The chunk ends on the backslash, so the quote that follows it is part of the string.
        self.proto.incoming('{"op": "test", "s": "a\\')
        self.proto.incoming('"b}"}')

        self.assertEqual(self.received, [{"op": "test", "s": 'a"b}'}])
        self.assertEqual(self.proto.buffer, "")

    def test_message_fed_one_character_at_a_time(self) -> None:
        text = '{"op": "test", "s": "a\\"}b", "n": [1, {"k": 2}]}{"op": "test", "n": 2}'

        for char in text:
            self.proto.incoming(char)

        self.assertEqual(
            self.received,
            [{"op": "test", "s": 'a"}b', "n": [1, {"k": 2}]}, {"op": "test", "n": 2}],
        )
        self.assertEqual(self.proto.buffer, "")

    def test_quotes_outside_of_an_object_are_ignored(self) -> None:
        self.proto.incoming('he said "hi {"op": "test"}')

        self.assertEqual(self.received, [{"op": "test"}])

    def test_stray_closing_braces_are_ignored(self) -> None:
        self.proto.incoming('}}{"op": "test"}}')

        self.assertEqual(self.received, [{"op": "test"}])
        self.assertEqual(self.proto.buffer, "")

    def test_many_messages_in_one_call(self) -> None:
        # Messages are handled in a loop, so their number is not limited by the recursion depth.
        n = 5000
        self.proto.incoming('{"op": "test"}' * n)

        self.assertEqual(len(self.received), n)

    def test_stray_opening_brace_does_not_hold_back_a_following_message(self) -> None:
        self.proto.incoming('{"garbage": ')
        self.assertNotEqual(self.proto.buffer, "")

        self.proto.incoming('{"op": "test", "n": 1}')

        self.assertEqual(self.received, [{"op": "test", "n": 1}])
        self.assertEqual(self.proto.buffer, "")
        # The scanner starts from scratch, so the next messages are not affected either.
        self.proto.incoming('{"op": "test", "n"')
        self.proto.incoming(": 2}")
        self.assertEqual(self.received, [{"op": "test", "n": 1}, {"op": "test", "n": 2}])

    def test_stray_opening_brace_swallows_messages_split_across_calls(self) -> None:
        # Only data that is exactly one message gets out. Anything else is still scanned as a
        # part of the incomplete message, up to max_message_size.
        self.proto.incoming('{"garbage": ')

        self.proto.incoming('{"op": "test", "n"')
        self.proto.incoming(": 1}")

        self.assertEqual(self.received, [])

    def test_object_without_op_inside_a_pending_message_is_kept(self) -> None:
        self.proto.incoming('{"op": "test", "data": ')
        self.proto.incoming('{"a": 1}')
        self.assertEqual(self.received, [])

        self.proto.incoming("}")

        self.assertEqual(self.received, [{"op": "test", "data": {"a": 1}}])
        self.assertEqual(self.proto.buffer, "")

    def test_incomplete_message_is_dropped_above_max_message_size(self) -> None:
        self.proto.max_message_size = 100

        self.proto.incoming('{"op": "test", "data": "' + "x" * 60)
        self.assertNotEqual(self.proto.buffer, "")
        self.proto.incoming("x" * 60)

        self.assertEqual(self.proto.buffer, "")
        self.node.get_logger().error.assert_called_once()
        # The next message is not affected.
        self.proto.incoming('{"op": "test", "n": 1}')
        self.assertEqual(self.received, [{"op": "test", "n": 1}])

    def test_incomplete_message_at_max_message_size_is_kept(self) -> None:
        text = '{"op": "test", "data": "' + "x" * 60 + '"}'
        self.proto.max_message_size = len(text)

        self.proto.incoming(text[:-1])
        self.proto.incoming(text[-1:])

        self.assertEqual(len(self.received), 1)

    def test_complete_message_larger_than_max_message_size_is_accepted(self) -> None:
        # The limit is for what is kept while waiting for the rest of a message.
        self.proto.max_message_size = 50

        self.proto.incoming('{"op": "test", "data": "' + "x" * 100 + '"}')

        self.assertEqual(len(self.received), 1)

    def test_garbage_is_not_kept(self) -> None:
        self.proto.max_message_size = 50

        self.proto.incoming("x" * 1000)

        self.assertEqual(self.proto.buffer, "")
        self.node.get_logger().error.assert_not_called()

    def _deserialized_size(self, chunks: list[str]) -> int:
        """Feed the chunks and return the number of characters handed to the JSON parser."""
        with mock.patch.object(
            self.proto, "deserialize", wraps=self.proto.deserialize
        ) as deserialize:
            for chunk in chunks:
                self.proto.incoming(chunk)
        return sum(len(call.args[0]) for call in deserialize.call_args_list)

    def test_parsing_work_is_linear_for_nested_malformed_input(self) -> None:
        # Every "{" opens a new level, so trying each one as the start of a message is quadratic.
        text = '{"x":' * 2000 + "}" * 2000

        self.assertLessEqual(self._deserialized_size([text]), 2 * len(text))
        self.assertEqual(self.received, [])

    def test_parsing_work_is_linear_for_a_long_tail_under_nesting(self) -> None:
        # One "}" is missing, so none of the 900 levels closes, and all of them share the tail.
        text = '{"a":' * 900 + "[" + "1," * 100_000 + "]" + "}" * 899

        self.assertLessEqual(self._deserialized_size([text]), 2 * len(text))
        self.assertEqual(self.received, [])

    def test_parsing_work_is_linear_when_data_arrives_in_small_chunks(self) -> None:
        text = '{"op": "test", "data": [' + "1, " * 3000 + "2]}"
        chunks = [text[i : i + 7] for i in range(0, len(text), 7)]
        self.proto.max_message_size = len(text)

        self.assertLessEqual(self._deserialized_size(chunks), 2 * len(text))
        self.assertEqual(len(self.received), 1)


if __name__ == "__main__":
    unittest.main()
