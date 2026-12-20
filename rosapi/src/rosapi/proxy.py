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

from typing import TYPE_CHECKING, cast

import rclpy.action
from rclpy.node import NodeNameNonExistentError
from ros2interface.api import type_completer
from ros2node.api import (
    get_node_names,
    get_publisher_info,
    get_service_server_info,
    get_subscriber_info,
)
from ros2service.api import get_service_names, get_service_names_and_types
from ros2topic.api import get_topic_names, get_topic_names_and_types

from .glob_helper import any_match, filter_globs

if TYPE_CHECKING:
    from collections.abc import Callable

    from rclpy.node import Node

_node: Node | None = None


def init(node: Node) -> None:
    """
    Initialize proxy module with a rclpy.node.Node for further use.

    This function has to be called before any other for the module to work.

    :param node: The rclpy node to use for service calls.
    :type node: Node
    """
    global _node
    _node = node


def get_topics(
    topics_pub_glob: list[str] | None,
    topics_sub_glob: list[str] | None,
    include_hidden: bool = False,
) -> list[str]:
    """Return a list of all the active topics in the ROS system matching pub or sub globs."""
    topic_names = get_topic_names(node=_node, include_hidden_topics=include_hidden)

    # Determine overall topic visibility
    if topics_pub_glob is None or topics_sub_glob is None:
        combined_globs = None
    else:
        combined_globs = list(set(topics_pub_glob + topics_sub_glob))

    # Sort for deterministic output.
    return sorted(filter_globs(combined_globs, topic_names))


def get_interfaces() -> list[str]:
    """Return a list of all the types in the ROS system."""
    return type_completer()


def get_topics_and_types(
    topics_pub_glob: list[str] | None,
    topics_sub_glob: list[str] | None,
    include_hidden: bool = False,
) -> tuple[list[str], list[str]]:
    """Return filtered allowed topics and their types."""
    if topics_pub_glob is None or topics_sub_glob is None:
        combined_globs = None
    else:
        combined_globs = list(set(topics_pub_glob + topics_sub_glob))

    return get_publications_and_types(
        combined_globs, get_topic_names_and_types, include_hidden_topics=include_hidden
    )


def get_topics_for_type(
    topic_type: str,
    topics_pub_glob: list[str] | None,
    topics_sub_glob: list[str] | None,
    include_hidden: bool = False,
) -> list[str]:
    topic_names_and_types = get_topic_names_and_types(
        node=_node, include_hidden_topics=include_hidden
    )
    # topic[0] has the topic name and topic[1] has the type wrapped in a list.
    topics_for_type = [topic[0] for topic in topic_names_and_types if topic[1][0] == topic_type]

    if topics_pub_glob is None or topics_sub_glob is None:
        combined_globs = None
    else:
        combined_globs = list(set(topics_pub_glob + topics_sub_glob))

    return filter_globs(combined_globs, topics_for_type)


def get_services(services_glob: list[str] | None, include_hidden: bool = False) -> list[str]:
    """Return a list of all the services advertised in the ROS system."""
    # Filter the list of services by whether they are public before returning.
    service_names = get_service_names(node=_node, include_hidden_services=include_hidden)
    return filter_globs(services_glob, service_names)


def get_services_and_types(
    services_glob: list[str] | None, include_hidden: bool = False
) -> tuple[list[str], list[str]]:
    return get_publications_and_types(
        services_glob,
        get_service_names_and_types,
        include_hidden_services=include_hidden,
    )


def get_services_for_type(
    service_type: str, services_glob: list[str] | None, include_hidden: bool = False
) -> list[str]:
    """Return a list of services as specific service type."""
    # Filter the list of services by whether they are public before returning.
    services_names_and_types = get_service_names_and_types(
        node=_node, include_hidden_services=include_hidden
    )
    # service[0] has the topic name and service[1] has the type wrapped in a list.
    services_for_type = [
        service[0] for service in services_names_and_types if service[1][0] == service_type
    ]
    return filter_globs(services_glob, services_for_type)


def get_publications_and_types(
    glob: list[str] | None,
    getter_function: Callable,
    **include_hidden_publications: bool,
) -> tuple[list[str], list[str]]:
    """
    Get a list of topic or service publications and their types.

    :param glob: A glob pattern to filter the publications.
    :type glob: list[str] | None
    :param getter_function: A function to get the names and types of publications.
    :type getter_function: Callable
    :param include_hidden_publications: Keyword arguments to specify whether to include hidden publications.
    :type include_hidden_publications: dict
    :return: A tuple of filtered publication names and their types.
    :rtype: tuple
    """
    publication_names_and_types = getter_function(node=_node, **include_hidden_publications)
    # publication[0] has the publication name and publication[1] has the type wrapped in a list.
    all_publications = [publication[0] for publication in publication_names_and_types]
    filtered_publications = filter_globs(glob, all_publications)
    filtered_publication_types = [
        publication[1][0]
        for publication in publication_names_and_types
        if publication[0] in filtered_publications
    ]
    return filtered_publications, filtered_publication_types


def get_nodes(include_hidden: bool = False) -> list[str]:
    """Return a list of all the nodes registered in the ROS system."""
    node_names = get_node_names(node=_node, include_hidden_nodes=include_hidden)
    return [node_name.full_name for node_name in node_names]


def get_node_info(
    node_name: str, include_hidden: bool = False
) -> tuple[list[str], list[str], list[str]] | None:
    node_names = get_node_names(node=_node, include_hidden_nodes=include_hidden)
    if node_name in [n.full_name for n in node_names]:
        # Only the name of each item is required as output.
        try:
            subscribers = get_node_subscriptions(node_name)
            publishers = get_node_publications(node_name)
            services = get_node_services(node_name)
        except NodeNameNonExistentError:
            # The node went away after the check above.
            return None

        return subscribers, publishers, services
    return None


def get_node_publications(node_name: str) -> list[str]:
    """Return a list of topic names that are being published by the specified node."""
    publishers = get_publisher_info(node=_node, remote_node_name=node_name)
    return [publisher.name for publisher in publishers]


def get_node_subscriptions(node_name: str) -> list[str]:
    """Return a list of topic names that are being subscribed by the specified node."""
    subscribers = get_subscriber_info(node=_node, remote_node_name=node_name)
    return [subscriber.name for subscriber in subscribers]


def get_node_services(node_name: str) -> list[str]:
    """Return a list of service names that are being hosted by the specified node."""
    services = get_service_server_info(node=_node, remote_node_name=node_name)
    return [service.name for service in services]


def get_node_service_types(node_name: str) -> list[str]:
    """Return a list of service types that are being hosted by the specified node."""
    services = get_service_server_info(node=_node, remote_node_name=node_name)
    return [service.types[0] for service in services]


def get_topic_type(
    topic: str, topics_pub_glob: list[str] | None, topics_sub_glob: list[str] | None
) -> str:
    """Return the type of the specified ROS topic."""
    # Note: this doesn't consider hidden topics.
    topics, types = get_topics_and_types(topics_pub_glob, topics_sub_glob)
    try:
        return types[topics.index(topic)]
    except ValueError:
        # Return empty string if the topic is not present.
        return ""


def filter_action_servers(topics: list[str]) -> list[str]:
    """Return a list of action servers."""
    # Note(@jubeira): filtering by topic should be enough; services can be taken into account as well.
    action_servers = []
    possible_action_server = ""
    possibility = [0, 0]

    action_topics = ["feedback", "status"]
    for topic in sorted(topics):
        split = topic.split("/")
        if len(split) >= 4:
            topic_name = split.pop()
            action_prefix = split.pop()
            if action_prefix != "_action":
                continue

            namespace = "/".join(split)
            if possible_action_server != namespace:
                possible_action_server = namespace
                possibility = [0, 0]
            if possible_action_server == namespace and topic_name in action_topics:
                possibility[action_topics.index(topic_name)] = 1
            if all(p == 1 for p in possibility):
                action_servers.append(possible_action_server)
                possibility = [0, 0]

    return action_servers


def get_service_type(service: str, services_glob: list[str] | None) -> str:
    """Return the type of the specified ROS service,."""
    # Note: this doesn't consider hidden services.
    services, types = get_services_and_types(services_glob)
    try:
        return types[services.index(service)]
    except ValueError:
        # Return empty string if the service is not present.
        return ""


def get_channel_info(
    channel: str,
    channels_glob: list[str] | None,
    getter_function: Callable,
    include_hidden: bool = False,
) -> list[str]:
    """
    Return a list of node names that are publishing on a specified channel.

    A channel may include topic publishers, subscribers, or service providers.

    :param channel: The name of the channel to query.
    :type channel: str
    :param channels_glob: A list of glob patterns to filter the channels.
    :type channels_glob: list[str] | None
    :param getter_function: A function to get the channel information for a given node.
    :type getter_function: Callable
    :param include_hidden: Whether to include hidden nodes in the search.
    :type include_hidden: bool
    :return: A list of node names that match the specified channel.
    :rtype: list[str]
    """
    if any_match(str(channel), channels_glob):
        channel_info_list = []
        node_list = get_nodes(include_hidden)
        for node in node_list:
            try:
                channel_info = getter_function(node)
            except NodeNameNonExistentError:
                # The node went away after get_nodes() listed it.
                continue
            if channel in channel_info:
                channel_info_list.append(node)
        return channel_info_list
    return []


def get_publishers(
    topic: str, topics_pub_glob: list[str] | None, include_hidden: bool = False
) -> list[str]:
    """Return a list of node names that are publishing the specified topic."""
    return get_channel_info(
        topic, topics_pub_glob, get_node_publications, include_hidden=include_hidden
    )


def get_subscribers(
    topic: str, topics_sub_glob: list[str] | None, include_hidden: bool = False
) -> list[str]:
    """Return a list of node names that are subscribing to the specified topic."""
    return get_channel_info(
        topic, topics_sub_glob, get_node_subscriptions, include_hidden=include_hidden
    )


def get_service_providers(
    queried_type: str, services_glob: list[str] | None, include_hidden: bool = False
) -> list[str]:
    """Return a list of node names that are advertising a service with the specified type."""
    return get_channel_info(
        queried_type,
        services_glob,
        get_node_service_types,
        include_hidden=include_hidden,
    )


def get_service_node(
    queried_type: str, services_glob: list[str] | None, include_hidden: bool = False
) -> str:
    """Return the name of the node that is providing the given service, or empty string."""
    node_name = get_channel_info(
        queried_type, services_glob, get_node_services, include_hidden=include_hidden
    )
    if node_name:
        return node_name[0]
    return ""


def get_action_type(action_name: str) -> str:
    """
    Return the type of the specified ROS action.

    If the action does not exist, an empty string is returned.
    """
    node = cast("Node", _node)
    # Node.get_action_names_and_types() was added in Lyrical and the rclpy.action function
    # was removed in Rolling. Jazzy and Kilted only have the function.
    if hasattr(node, "get_action_names_and_types"):
        names_and_types = node.get_action_names_and_types()
    else:
        names_and_types = rclpy.action.get_action_names_and_types(  # type: ignore[attr-defined,unused-ignore]
            node
        )

    for name, types in names_and_types:
        if name == action_name and types:
            return types[0]

    return ""
