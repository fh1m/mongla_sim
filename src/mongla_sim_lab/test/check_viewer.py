#!/usr/bin/env python3
"""Require actual frames for both routed cameras from the read-only viewer socket."""

import argparse
import asyncio
import json
import struct

from websockets.asyncio.client import connect
from websockets.typing import Subprotocol

TOPICS = {f'/mongla/vision/{camera}/image_raw' for camera in ('forward', 'downward')}


async def check(port):
    frames = {}
    subscribed = {}
    # Match the Batighor/Lichtblick client: current bridge accepts the SDK
    # protocol, while older bridges accept the legacy protocol.
    protocols = [Subprotocol(name) for name in ('foxglove.websocket.v1', 'foxglove.sdk.v1')]
    async with connect(f'ws://127.0.0.1:{port}', subprotocols=protocols,
                       proxy=None, max_size=4 * 1024 * 1024) as socket:
        if socket.subprotocol not in protocols:
            raise RuntimeError('viewer refused the Foxglove protocol')
        while set(frames) != TOPICS:
            message = await socket.recv()
            if isinstance(message, str):
                payload = json.loads(message)
                if payload.get('op') != 'advertise':
                    continue
                channels = []
                for channel in payload['channels']:
                    topic = channel['topic']
                    if topic in TOPICS and topic not in subscribed.values():
                        if channel.get('schemaName') not in ('sensor_msgs/msg/Image', 'sensor_msgs/Image'):
                            raise RuntimeError(f'{topic}: unexpected schema {channel.get("schemaName")}')
                        subscription = len(subscribed) + 1
                        subscribed[subscription] = topic
                        channels.append({'id': subscription, 'channelId': channel['id']})
                if channels:
                    await socket.send(json.dumps({'op': 'subscribe', 'subscriptions': channels}))
            elif len(message) > 100_000 and message[0] == 1:
                subscription, stamp = struct.unpack_from('<IQ', message, 1)
                if subscription in subscribed:
                    frames[subscribed[subscription]] = {'bytes': len(message) - 13, 'bridge_stamp_ns': stamp}
    return frames


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=18796)
    args = parser.parse_args()
    print(json.dumps(asyncio.run(asyncio.wait_for(check(args.port), timeout=10)), indent=2))


if __name__ == '__main__':
    main()
