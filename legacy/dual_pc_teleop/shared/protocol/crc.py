"""Reflected CRCs used by the serial protocols."""


def _reflected_crc(data, initial, polynomial):
    value = initial
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (polynomial if value & 1 else 0)
    return value


def crc8(data):
    return _reflected_crc(data, 0xFF, 0x8C)


def crc16(data):
    return _reflected_crc(data, 0xFFFF, 0x8408)
