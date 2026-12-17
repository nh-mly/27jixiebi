"""Connection setup for the supported teleoperation transports."""

import argparse
import json
from pathlib import Path

from configs.roles import ROOT
from shared.protocol.codec import DEFAULT_TIMEOUT_MS
from .base import CommandSender
from .udp_transport import DatagramLink, UdpTransport, endpoint, load_key


# JSON syntax is a YAML subset and keeps the PC tools dependency-free.
NETWORK_CONFIG = json.loads((ROOT / "configs/communication.yaml").read_text(encoding="utf-8"))


def axis_number(name):
    name = name.lower()
    if name not in ("j0", "j1", "j2", "j3", "j4", "j5"):
        raise argparse.ArgumentTypeError("use a joint name from J0 to J5")
    return int(name[1])


def add_link_arguments(parser, *, sender, required=True, legacy=False):
    network = NETWORK_CONFIG["legacy_network" if legacy else "network"]
    parser.add_argument("--network", choices=("udp", "grpc", "grpc-lan"), default=network,
                        help="UDP, authenticated gRPC, or plaintext gRPC for a trusted LAN")
    parser.add_argument("--bind-ip", help="local IPv4 for UDP or the gRPC server")
    parser.add_argument("--peer-ip", required=required, help="other computer's IPv4 address")
    parser.add_argument("--port", type=int, help="local port (receiver default 50050, UDP sender 50051)")
    parser.add_argument("--peer-port", type=int, help="remote port (sender default 50050, UDP receiver 50051)")
    if sender:
        parser.add_argument("--grpc-ca", type=Path, help="PEM CA certificate for the gRPC server")
    else:
        parser.add_argument("--grpc-cert", type=Path, help="PEM gRPC server certificate")
        parser.add_argument("--grpc-key", type=Path, help="PEM gRPC server private key")
        parser.add_argument("--timeout-ms", type=int, default=NETWORK_CONFIG.get("timeout_ms", DEFAULT_TIMEOUT_MS),
                            help="remote target lifetime (100..500 ms)")


def open_link(args, *, sender=False):
    if not args.bind_ip and (args.network == "udp" or not sender):
        raise ValueError("--bind-ip is required for UDP and the gRPC server")
    local_port = args.port if args.port is not None else NETWORK_CONFIG["udp_source_port" if sender else "target_port"]
    peer_port = args.peer_port if args.peer_port is not None else NETWORK_CONFIG["target_port" if sender else "udp_source_port"]
    if not sender and not 100 <= args.timeout_ms <= 500:
        raise ValueError("--timeout-ms must be 100..500")
    if args.network == "udp":
        return DatagramLink(endpoint(args.bind_ip, local_port), endpoint(args.peer_ip, peer_port), load_key())

    try:
        from .grpc_transport import GrpcServerLink, GrpcTargetSender
    except ImportError as exc:
        raise ImportError("install rm_comm/requirements-grpc.txt to use gRPC") from exc
    lan = args.network == "grpc-lan"
    if sender:
        if args.bind_ip is not None or args.port is not None:
            raise ValueError("gRPC send uses --peer-ip/--peer-port, with no --bind-ip or --port")
        if lan and args.grpc_ca is not None:
            raise ValueError("omit --grpc-ca with --network grpc-lan")
        if not lan and args.grpc_ca is None:
            raise ValueError("--network grpc send requires --grpc-ca")
        peer = endpoint(args.peer_ip, peer_port)
        return GrpcTargetSender(peer) if lan else GrpcTargetSender(peer, load_key(), args.grpc_ca.read_bytes())

    if args.peer_port is not None:
        raise ValueError("gRPC receiver uses --port, with no --peer-port")
    if lan and (args.grpc_cert is not None or args.grpc_key is not None):
        raise ValueError("omit --grpc-cert and --grpc-key with --network grpc-lan")
    if not lan and (args.grpc_cert is None or args.grpc_key is None):
        raise ValueError("--network grpc receiver requires --grpc-cert and --grpc-key")
    local = endpoint(args.bind_ip, local_port)
    peer_ip = endpoint(args.peer_ip, 1)[0]
    if lan:
        return GrpcServerLink(local, peer_ip)
    return GrpcServerLink(local, peer_ip, load_key(), args.grpc_cert.read_bytes(), args.grpc_key.read_bytes())


def open_sender(args) -> CommandSender:
    link = open_link(args, sender=True)
    if args.network == "udp":
        return UdpTransport(link)
    from .grpc_transport import GrpcTransport

    return GrpcTransport(link)
