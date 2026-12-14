"""Decode one MaixCAM2 UART V2 packet, without hardware dependencies."""
import struct
import sys
from functools import reduce
from operator import xor

BODY = struct.Struct("<2sBBBBhhHHHBH")

def decode(packet):
    if len(packet) != 20 or packet[:4] != b"\xaa\x55\x02\x03":
        raise ValueError("Unexpected length, header or version")
    if reduce(xor, packet[2:-1]) != packet[-1]:
        raise ValueError("XOR mismatch")
    fields = BODY.unpack(packet[:-1])[3:]
    return dict(zip("state confidence_pct position_mm velocity_mm_s cx cy width lost sequence".split(), fields))

if __name__ == "__main__":
    if len(sys.argv) > 1:
        print(decode(bytes.fromhex(" ".join(sys.argv[1:]))))
    else:
        body = BODY.pack(b"\xaa\x55",2,3,1,90,-35,123,310,240,15,0,65535)
        packet = body + bytes([reduce(xor, body[2:])])
        assert decode(packet)["position_mm"] == -35
        for bad in [packet[:-1], packet[:-1]+bytes([packet[-1]^1]), bytes(20)]:
            try:
                decode(bad)
            except ValueError:
                continue
            raise AssertionError("Invalid frame accepted")
        print("UART V2 checks passed")
