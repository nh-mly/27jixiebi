"""MQTT binding for the official CustomControl and CustomByteBlock topics."""

from contextlib import contextmanager
import json
import secrets
from threading import Event
import time

from ..protocol.arm import ArmCommand, decode_feedback, encode_command


def protobuf_messages():
    try:
        from google.protobuf import descriptor_pb2, descriptor_pool, message_factory
    except ImportError as exc:
        raise RuntimeError("terminal requires protobuf; see rm_comm/README.md") from exc

    spec = descriptor_pb2.FileDescriptorProto(name="rm2027_custom_terminal.proto", syntax="proto3")
    names = ("CustomControl", "CustomByteBlock")
    for name in names:
        message = spec.message_type.add(name=name)
        message.field.add(
            name="data", number=1, label=descriptor_pb2.FieldDescriptorProto.LABEL_OPTIONAL,
            type=descriptor_pb2.FieldDescriptorProto.TYPE_BYTES,
        )
    pool = descriptor_pool.DescriptorPool()
    pool.Add(spec)
    return tuple(message_factory.GetMessageClass(pool.FindMessageTypeByName(name)) for name in names)


@contextmanager
def connect(robot_id, host, port, handler=None):
    try:
        from paho.mqtt import client as mqtt
    except ImportError as exc:
        raise RuntimeError("terminal requires paho-mqtt; see rm_comm/README.md") from exc

    ready = Event()
    disconnected = Event()
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=str(robot_id),
                         clean_session=True, reconnect_on_failure=False)

    def on_connect(client, userdata, flags, reason_code, properties):
        if reason_code.is_failure:
            disconnected.set()
        elif handler is not None:
            client.subscribe("CustomByteBlock", qos=0)
        else:
            ready.set()

    def on_subscribe(client, userdata, mid, reason_codes, properties):
        if not reason_codes or any(code.is_failure for code in reason_codes):
            disconnected.set()
        else:
            ready.set()

    def on_disconnect(client, userdata, flags, reason_code, properties):
        disconnected.set()

    client.on_connect = on_connect
    client.on_subscribe = on_subscribe
    client.on_disconnect = on_disconnect
    if handler is not None:
        client.on_message = handler
    client.connect(host, port, keepalive=10)
    client.loop_start()
    try:
        deadline = time.monotonic() + 5.0
        while not ready.wait(0.05):
            if disconnected.is_set() or time.monotonic() >= deadline:
                raise RuntimeError("MQTT connection or subscription was not accepted")
        yield client, disconnected
    finally:
        client.disconnect()
        client.loop_stop()


def send(robot_id, host, port, *, mask, target, hz, duration, on_feedback=None):
    custom_control, custom_byte_block = protobuf_messages()
    session = secrets.randbits(32)
    sequence = 0
    encode_command(ArmCommand(0, session, mask, True, target))

    def on_message(client, userdata, message):
        _show_feedback(custom_byte_block, message.payload, on_feedback)

    with connect(robot_id, host, port, on_message if on_feedback else None) as (client, disconnected):
        def publish(requested):
            nonlocal sequence
            command = ArmCommand(sequence, session, mask if requested else 0, requested, target)
            envelope = custom_control(data=encode_command(command))
            info = client.publish("CustomControl", envelope.SerializeToString(), qos=0, retain=False)
            info.wait_for_publish(timeout=1.0)
            if not info.is_published():
                raise RuntimeError("MQTT publish did not complete")
            sequence = (sequence + 1) & 0xFFFFFFFF

        deadline = time.monotonic() + duration
        try:
            while not disconnected.is_set() and time.monotonic() < deadline:
                started = time.monotonic()
                publish(True)
                disconnected.wait(max(0.0, min(deadline, started + 1 / hz) - time.monotonic()))
            if disconnected.is_set():
                raise RuntimeError("MQTT disconnected during command preview")
        finally:
            if not disconnected.is_set():
                # Keep the normal rate limit for the release frame as well.
                disconnected.wait(1 / hz)
            if not disconnected.is_set():
                publish(False)


def _show_feedback(message_type, payload, emit):
    from google.protobuf.message import DecodeError

    try:
        frame = message_type.FromString(payload)
        status = decode_feedback(frame.data)
    except (ValueError, DecodeError) as exc:
        status = {"feedback_error": str(exc)}
    emit(json.dumps(status))


def watch(robot_id, host, port, duration, emit=print):
    _, custom_byte_block = protobuf_messages()

    def on_message(client, userdata, message):
        _show_feedback(custom_byte_block, message.payload, emit)

    with connect(robot_id, host, port, on_message) as (_, disconnected):
        if disconnected.wait(duration or None):
            raise RuntimeError("MQTT disconnected during feedback monitoring")
