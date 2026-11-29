"""Packet layer: Header, Beacon and Data packets with CRC-8/CRC-16 protection.

Bit layouts follow the article:
  Header: ver(2) typ(3) mod(2) spd(2) len(8) + CRC-8      -> 25 bits
  Beacon: callsign(53, Base38) qth(25) mode(4) + CRC-8    -> 90 bits
  Data:   reserved(20) payload(8..216) + CRC-16
"""

import typing
from dataclasses import dataclass
from enum import Enum

import numpy as np
import numpy.typing as npt

from .crc import crc8_lte, crc16_ccitt, crc, POLY_ITU_LTE


class PacketCRCMissmatch(Exception):
    pass


class PacketType(Enum):
    BEACON = 0
    DATA = 4
    # Broadcast (non-ARQ) frames are Data-shaped but must never be fed to
    # the ARQ reassembler: in a Data frame the 20-bit reserved field is
    # the link-control word, while a broadcast leaves it zero and carries
    # its own framing in the payload. A distinct type codepoint keeps the
    # two apart on the wire.
    BCAST = 6


class ModType(Enum):
    BPSK = 0
    QPSK = 1
    QAM16 = 2


class CCSpeed(Enum):
    R13 = 0
    R12 = 1
    R23 = 2
    R34 = 3


class BeaconMode(Enum):
    BEACON = 15


# --- Base38 callsign codec -------------------------------------------------

ALPHABET = " 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/"
BASE_CALL = len(ALPHABET)
MAX_CALL_LEN = 10


def callsign_to_int(callsign: str) -> int:
    s = callsign.strip().upper()[:MAX_CALL_LEN].ljust(MAX_CALL_LEN, " ")
    val = 0
    for char in s:
        val = val * BASE_CALL + ALPHABET.index(char)
    return val


def int_to_callsign(val: int) -> str:
    if not 0 <= val < BASE_CALL ** MAX_CALL_LEN:
        raise ValueError("callsign value out of range")
    chars = []
    for _ in range(MAX_CALL_LEN):
        chars.append(ALPHABET[val % BASE_CALL])
        val //= BASE_CALL
    return "".join(reversed(chars)).strip()


# --- 6-character QTH locator codec (FT8-style, extended to 6 chars) --------

QTH6_SPAN = 18 * 18 * 10 * 10 * 24 * 24


def qth6_to_int(qth: str) -> int:
    q = qth.upper()
    assert len(q) == 6
    # field A-R, square 0-9, subsquare A-X (the C twin refuses the rest)
    if not ("A" <= q[0] <= "R" and "A" <= q[1] <= "R" and "0" <= q[2] <= "9"
            and "0" <= q[3] <= "9" and "A" <= q[4] <= "X" and "A" <= q[5] <= "X"):
        raise ValueError(f"not a 6-character Maidenhead locator: {qth!r}")

    off = ord('A')
    lon_field = ord(q[0]) - off
    lat_field = ord(q[1]) - off
    lon_sq = int(q[2])
    lat_sq = int(q[3])
    lon_sub = ord(q[4]) - off
    lat_sub = ord(q[5]) - off

    val = lon_field
    val = val * 18 + lat_field
    val = val * 10 + lon_sq
    val = val * 10 + lat_sq
    val = val * 24 + lon_sub
    val = val * 24 + lat_sub
    return val


def int_to_qth6(val: int) -> str:
    if not 0 <= val < QTH6_SPAN:
        raise ValueError("locator value out of range")
    lat_sub = val % 24
    val //= 24
    lon_sub = val % 24
    val //= 24
    lat_sq = val % 10
    val //= 10
    lon_sq = val % 10
    val //= 10
    lat_field = val % 18
    val //= 18
    lon_field = val % 18

    off = ord('A')
    return f"{chr(lon_field + off)}{chr(lat_field + off)}{lon_sq}{lat_sq}{chr(lon_sub + off)}{chr(lat_sub + off)}"


# --- Packet base classes ---------------------------------------------------

class PacketBase:
    @staticmethod
    def _to_bits(val: int, count: int) -> npt.NDArray[np.uint8]:
        val = val & ((1 << count) - 1)
        bytes_count = (count + 7) // 8
        val_bytes = val.to_bytes(bytes_count, byteorder='big')
        val_array = np.frombuffer(val_bytes, dtype=np.uint8)
        return np.unpackbits(val_array)[-count:]

    @staticmethod
    def _from_bits(bits: npt.NDArray[np.uint8]) -> int:
        pad_width = (8 - (len(bits) % 8)) % 8
        padded_bits = np.pad(bits, (pad_width, 0), mode="constant", constant_values=0)
        bytes_array = np.packbits(padded_bits)
        return int.from_bytes(bytes_array.tobytes(), byteorder='big')

    @classmethod
    def _calc_crc(cls, data: npt.NDArray[np.uint8]) -> int:
        raise NotImplementedError

    @classmethod
    def _append_crc(cls, data: npt.NDArray[np.uint8]) -> npt.NDArray[np.uint8]:
        crc_val = cls._calc_crc(data)
        return np.concatenate([data, cls._to_bits(crc_val, cls.CRC_SIZE)])

    @classmethod
    def _check_crc(cls, data: npt.NDArray[np.uint8], crc_data: npt.NDArray[np.uint8],
                   raise_exception: bool = True) -> bool:
        crc_our = cls._calc_crc(data)
        crc_their = cls._from_bits(crc_data)

        ok = crc_our == crc_their

        if raise_exception and not ok:
            raise PacketCRCMissmatch("Packet CRC missmatch")

        return ok

    @classmethod
    def _extract_data(cls, bits: npt.NDArray[np.uint8], check_crc: bool) -> npt.NDArray[np.uint8]:
        data = bits[:-cls.CRC_SIZE]
        crc_data = bits[-cls.CRC_SIZE:]
        if check_crc:
            cls._check_crc(data, crc_data)
        return data


class PacketCRC8(PacketBase):
    CRC_SIZE: typing.ClassVar[int] = 8

    @classmethod
    def _calc_crc(cls, data: npt.NDArray[np.uint8]) -> int:
        return crc8_lte(data)


class PacketCRC16(PacketBase):
    CRC_SIZE: typing.ClassVar[int] = 16

    @classmethod
    def _calc_crc(cls, data: npt.NDArray[np.uint8]) -> int:
        return crc16_ccitt(data)


# --- Concrete packets ------------------------------------------------------

@dataclass
class Header(PacketCRC8):
    PACKET_SIZE: typing.ClassVar[int] = 17 + PacketCRC8.CRC_SIZE

    ver: int
    typ: PacketType
    mod: ModType
    spd: CCSpeed
    len: int

    # NET KEY. The link-control word carries no station or net identity
    # (20 bits: seq, ack, rung request, SNR, frequency correction, flags),
    # so a stranger's CRC-valid frame on the same frequency used to be
    # taken for the peer's: its sequence numbers, acks and rung requests
    # went straight into our ARQ and ladder (measured: 25 stranger frames
    # per minute accepted, experiments/interference.py). A net key seeds
    # the HEADER CRC-8 (seed 0xFF ^ key, so key 0 is the article's
    # unchanged CRC and the worked examples still verify): a foreign link
    # frame fails at the header, 0.27 s in at NORMAL, before its data
    # block costs the receiver anything and before its link-control word
    # reaches the station. Beacons and broadcasts are for everyone: those
    # PUBLIC types are still accepted under key 0 by a keyed receiver. A
    # foreign frame passes the keyed check with probability 1/256 per
    # attempt, the same as noise always did.
    PUBLIC_TYPES = (PacketType.BEACON.value, PacketType.BCAST.value)
    # STATION ADDRESSING (twin of cport/src/packets.c): the destination of
    # a link or stats frame (DATA 4, EXT_DATA 5, BCSTAT 7 -- the last two
    # exist only in the C stack) rides in the same seed, XORed in as
    # addr_hash(dst). Id 0 is unaddressed and hashes to 0, so every frame
    # built without an address is unchanged. The CRC is linear in the seed
    # and has a constant term, so a header addressed to another station
    # never passes, rather than 1 time in 256.
    ADDRESSED_TYPES = (4, 5, 7)

    @staticmethod
    def addr_hash(station_id: int) -> int:
        return (int(station_id) * 0x9D) & 0xFF

    @staticmethod
    def _crc_keyed(data: npt.NDArray[np.uint8], net_key: int,
                   addr: int = 0) -> int:
        typ = Header._from_bits(data[2:5])
        # A beacon identifies the station to every listener, so it is
        # public on transmit too: always built (and first checked) under
        # key 0. BCAST keeps the sender's key (cport/src/packets.c).
        if typ == PacketType.BEACON.value:
            net_key = 0
        seed = 0xFF ^ (int(net_key) & 0xFF)
        if typ in Header.ADDRESSED_TYPES:
            seed ^= Header.addr_hash(addr)
        return crc(data, POLY_ITU_LTE, seed, 8)

    def encode(self, net_key: int = 0, addr: int = 0) -> npt.NDArray[np.uint8]:
        ver = self._to_bits(self.ver, 2)
        typ = self._to_bits(self.typ.value, 3)
        mod = self._to_bits(self.mod.value, 2)
        spd = self._to_bits(self.spd.value, 2)
        length = self._to_bits(self.len, 8)

        data = np.concatenate([ver, typ, mod, spd, length])

        return np.concatenate([data, self._to_bits(self._crc_keyed(data, net_key, addr), self.CRC_SIZE)])

    @classmethod
    def decode(cls, bits: npt.NDArray[np.uint8], check_crc: bool = True,
               net_key: int = 0, addr: int = 0) -> 'Header':
        assert bits.shape == (cls.PACKET_SIZE,)

        data = bits[:17]
        typ = cls._from_bits(data[2:5])
        if check_crc:
            their = cls._from_bits(bits[17:17 + cls.CRC_SIZE])
            ok = cls._crc_keyed(data, net_key, addr) == their
            if not ok and net_key != 0 and typ in cls.PUBLIC_TYPES:
                ok = cls._crc_keyed(data, 0) == their
            if not ok:
                raise PacketCRCMissmatch("Packet CRC missmatch")

        ver = cls._from_bits(data[0:2])
        mod = cls._from_bits(data[5:7])
        spd = cls._from_bits(data[7:9])
        length = cls._from_bits(data[9:17])

        return cls(ver, PacketType(typ), ModType(mod), CCSpeed(spd), length)


@dataclass
class Beacon(PacketCRC8):
    PACKET_SIZE: typing.ClassVar[int] = 82 + PacketCRC8.CRC_SIZE

    callsign: str
    qth: str
    mode: BeaconMode = BeaconMode.BEACON

    def encode(self) -> npt.NDArray[np.uint8]:
        call_val = callsign_to_int(self.callsign)
        qth_val = qth6_to_int(self.qth)

        call_bits = self._to_bits(call_val, 53)
        qth_bits = self._to_bits(qth_val, 25)
        mode_bits = self._to_bits(self.mode.value, 4)

        data = np.concatenate([call_bits, qth_bits, mode_bits])

        packet = self._append_crc(data)
        return packet

    @classmethod
    def decode(cls, bits: npt.NDArray, check_crc: bool = True) -> 'Beacon':
        assert bits.shape == (cls.PACKET_SIZE,)

        data = cls._extract_data(bits, check_crc)

        call_bits = data[0:53]
        qth_bits = data[53:78]
        flag_bits = data[78:82]

        call_val = cls._from_bits(call_bits)
        qth_val = cls._from_bits(qth_bits)
        mode = BeaconMode(cls._from_bits(flag_bits))

        return cls(int_to_callsign(call_val), int_to_qth6(qth_val), mode)


@dataclass
class Data(PacketCRC16):
    reserved: int
    payload: bytes

    def encode(self) -> npt.NDArray[np.uint8]:
        reserved = self._to_bits(self.reserved, 20)
        payload = np.unpackbits(np.frombuffer(self.payload, dtype=np.uint8))

        data = np.concatenate([reserved, payload])

        packet = self._append_crc(data)
        return packet

    @classmethod
    def decode(cls, bits: npt.NDArray[np.uint8], check_crc: bool = True) -> 'Data':
        assert bits.shape >= (44,)

        data = cls._extract_data(bits, check_crc)

        reserved = cls._from_bits(data[0:20])
        payload = np.packbits(data[20:]).tobytes()

        return cls(reserved, payload)


PACKET_CLASSES = {
    PacketType.BEACON: Beacon,
    PacketType.DATA: Data,
    PacketType.BCAST: Data,  # same layout, different meaning
}
