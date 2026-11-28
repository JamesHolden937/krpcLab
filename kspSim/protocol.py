"""kRPC's type system, server side.

The procedure signatures come from the game itself: ``data/services.bin`` is the
``KRPC.GetServices`` response recorded from a real instance, served back
verbatim (plus the ``Sim`` service below).  So a client cannot tell the stubs
apart, and every argument is decoded with the type the real server declared.

Class instances cross the wire as uint64 ids.  ``Registry`` hands them out.
Enumerations are sint32, a stream or an event its uint64 id.  A null argument or result is the
``is_null`` flag with no value; an item of a nullable type inside a tuple,
collection or structure carries a presence bool before its value; a
structure is the tuple of its fields (``Service.structs`` names them).
"""
import os

import krpc.schema.KRPC_pb2 as KRPC
from kspSim import fastpb
from krpc.decoder import Decoder
from krpc.encoder import Encoder
from krpc.types import (Types, ValueType, ClassType, EnumerationType,
                        MessageType, TupleType, ListType, SetType,
                        DictionaryType, StructType, StreamType, EventType,
                        clear_type_ids)

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
_TYPES = Types()


class Registry:
    """Object ids for everything a client may hold a handle to."""

    def __init__(self):
        self._by_id = {}
        self._next = 1

    def id_of(self, obj):
        oid = getattr(obj, "_object_id", None)
        if oid is None:
            oid = self._next
            self._next += 1
            obj._object_id = oid
            self._by_id[oid] = obj
        return oid

    def get(self, oid):
        return self._by_id.get(oid)


def _sim_service():
    """The one service the game does not have: lock-step time.

    ``AdvanceTo(ut)`` runs the physics to ``ut`` and returns the stream
    generation that carries the new state; ``Generation`` is streamed so a
    client can wait until its cached streams are at least that fresh.
    """
    svc = KRPC.Service(name="Sim")
    dbl = KRPC.Type(code=KRPC.Type.DOUBLE)
    u64 = KRPC.Type(code=KRPC.Type.UINT64)
    p = svc.procedures.add(name="AdvanceTo")
    p.parameters.add(name="ut", type=dbl)
    p.return_type.CopyFrom(u64)
    p = svc.procedures.add(name="get_Generation")
    p.return_type.CopyFrom(u64)
    p = svc.procedures.add(name="get_LatencyScale")
    p.return_type.CopyFrom(dbl)
    p = svc.procedures.add(name="set_LatencyScale")
    p.parameters.add(name="value", type=dbl)
    return svc


class Signatures:
    def __init__(self):
        raw = open(os.path.join(DATA, "services.bin"), "rb").read()
        services = KRPC.Services()
        services.ParseFromString(raw)
        services.services.append(_sim_service())
        # Served as recorded; the types are built without the ids, as the
        # client builds its own (a type is cached by its message's bytes).
        self.services_message = services
        services = clear_type_ids(KRPC.Services.FromString(services.SerializeToString()))
        register_structs(services)
        self.procs = {}
        for svc in services.services:
            for proc in svc.procedures:
                params = [_TYPES.as_type(p.type) for p in proc.parameters]
                defaults = [p.default_value if p.default_value else None
                            for p in proc.parameters]
                ret = (_TYPES.as_type(proc.return_type)
                       if proc.return_type.code != KRPC.Type.NONE
                       else None)
                self.procs[(svc.name, proc.name)] = (params, defaults, ret)

        # Each procedure's codecs, compiled once from its types (``decoder`` /
        # ``encoder``): the per-call path does no type dispatch at all.
        self.codecs = {}
        for key, (params, defaults, ret) in self.procs.items():
            self.codecs[key] = ([decoder(t) for t in params], defaults,
                                encoder(ret) if ret is not None else None)

    def decode_args(self, service, procedure, arguments, registry):
        """``arguments``: [(position, bytes)] (``fastpb.Call.arguments``)."""
        decs, defaults, _ = self.codecs[(service, procedure)]
        values = [None] * len(decs)
        given = 0
        for position, data in arguments:
            values[position] = None if data is None else decs[position](data, registry)
            given |= 1 << position
        for i, d in enumerate(defaults):
            if d is not None and not given & (1 << i):
                values[i] = decs[i](d, registry)
        return values

    def encode_result(self, service, procedure, value):
        enc = self.codecs[(service, procedure)][2]
        return b"" if enc is None else enc(value)


def zero(typ):
    """The empty value of ``typ``: a structure of empty fields."""
    if isinstance(typ, StructType):
        return tuple(zero(t) for t in typ.field_types)
    if isinstance(typ, (ListType, SetType)):
        return []
    if isinstance(typ, ValueType):
        code = typ.protobuf_type.code
        if code == KRPC.Type.STRING:
            return ""
        if code == KRPC.Type.BYTES:
            return b""
    return 0


def register_structs(services, types=_TYPES):
    """Give every structure type its fields, before any codec is built: a
    field may itself be a structure another service defines."""
    for svc in services.services:
        for st in svc.structs:
            typ = types.as_type(KRPC.Type(code=KRPC.Type.STRUCT,
                                          service=svc.name, name=st.name))
            if not typ.has_fields:
                typ.set_fields([(f.name, types.as_type(f.type)) for f in st.fields])


def _item_decoder(typ):
    """``decoder`` for a value at a position inside another value."""
    f = decoder(typ)
    if not typ.nullable:
        return f
    return lambda d, reg: f(d[1:], reg) if d[0] else None


def _item_encoder(typ):
    """``encoder`` for a value at a position inside another value."""
    f = encoder(typ)
    if not typ.nullable:
        return f
    return lambda v: b"\x00" if v is None else b"\x01" + f(v)


def decoder(typ):
    """A function (bytes, registry) -> value for kRPC type ``typ``: the same
    values ``decode`` gives, through ``fastpb``."""
    if isinstance(typ, ClassType):
        return lambda d, reg: reg.get(fastpb.dec_uvarint(d)) if d else None
    if isinstance(typ, EnumerationType):
        return lambda d, reg: fastpb.dec_zigzag(d)
    if isinstance(typ, ValueType):
        code = typ.protobuf_type.code
        f = {KRPC.Type.DOUBLE: fastpb.dec_double, KRPC.Type.FLOAT: fastpb.dec_float,
             KRPC.Type.SINT32: fastpb.dec_zigzag, KRPC.Type.SINT64: fastpb.dec_zigzag,
             KRPC.Type.UINT32: fastpb.dec_uvarint, KRPC.Type.UINT64: fastpb.dec_uvarint,
             KRPC.Type.BOOL: lambda d: bool(fastpb.dec_uvarint(d)),
             KRPC.Type.STRING: fastpb.dec_string, KRPC.Type.BYTES: fastpb.dec_bytes}[code]
        return lambda d, reg: f(d)
    if isinstance(typ, (StreamType, EventType)):
        return lambda d, reg: fastpb.dec_uvarint(d)
    if isinstance(typ, MessageType):
        if typ.python_type is KRPC.ProcedureCall:
            return lambda d, reg: fastpb.parse_call(d)
        return lambda d, reg: Decoder.decode_message(d, typ.python_type)
    if isinstance(typ, (TupleType, StructType)):
        decs = [_item_decoder(t) for t in _members(typ)]
        return lambda d, reg: tuple(f(i, reg) for i, f in zip(fastpb.dec_items(d), decs))
    if isinstance(typ, (ListType, SetType)):
        f = _item_decoder(typ.value_type)
        return lambda d, reg: [f(i, reg) for i in fastpb.dec_items(d)]
    if isinstance(typ, DictionaryType):
        fk, fv = _item_decoder(typ.key_type), _item_decoder(typ.value_type)
        return lambda d, reg: {fk(k, reg): fv(v, reg) for k, v in fastpb.dec_dict(d)}
    raise TypeError("cannot decode %s" % typ)


def encoder(typ):
    """A function value -> bytes for kRPC type ``typ``: the same bytes
    ``encode`` gives, through ``fastpb``."""
    if isinstance(typ, ClassType):
        return lambda v: fastpb.varint(v._object_id) if v is not None else b"\x00"
    if isinstance(typ, EnumerationType):
        return lambda v: fastpb.enc_zigzag(int(v))
    if isinstance(typ, ValueType):
        code = typ.protobuf_type.code
        if code == KRPC.Type.DOUBLE:
            return lambda v: fastpb.enc_double(float(v))
        if code == KRPC.Type.FLOAT:
            return lambda v: fastpb.enc_float(float(v))
        if code == KRPC.Type.BOOL:
            return lambda v: b"\x01" if v else b"\x00"
        if code in (KRPC.Type.SINT32, KRPC.Type.SINT64):
            return lambda v: fastpb.enc_zigzag(int(v))
        if code in (KRPC.Type.UINT32, KRPC.Type.UINT64):
            def uint(v):
                if v < 0:
                    raise ValueError("Value must be non-negative, got %d" % v)
                return fastpb.varint(int(v))
            return uint
        if code == KRPC.Type.STRING:
            return fastpb.enc_string
        if code == KRPC.Type.BYTES:
            return fastpb.enc_bytes
        raise TypeError("cannot encode %s" % typ)
    if isinstance(typ, (StreamType, EventType)):
        return lambda v: fastpb.varint(int(v))
    if isinstance(typ, MessageType):
        return lambda v: v.SerializeToString()
    if isinstance(typ, (TupleType, StructType)):
        encs = [_item_encoder(t) for t in _members(typ)]
        return lambda v: fastpb.enc_items([f(x) for x, f in zip(v, encs)])
    if isinstance(typ, (ListType, SetType)):
        f = _item_encoder(typ.value_type)
        return lambda v: fastpb.enc_items([f(x) for x in v])
    if isinstance(typ, DictionaryType):
        fk, fv = _item_encoder(typ.key_type), _item_encoder(typ.value_type)
        return lambda v: fastpb.enc_dict([(fk(k), fv(v[k])) for k in sorted(v)])
    raise TypeError("cannot encode %s" % typ)


def _members(typ):
    """A tuple's item types or a structure's field types, in wire order."""
    return typ.field_types if isinstance(typ, StructType) else typ.value_types


# The reference codec, through protobuf: what ``decoder``/``encoder`` must
# agree with byte for byte (tests/testPhysics.py).

def decode(data, typ, registry):
    if isinstance(typ, ClassType):
        oid = Decoder._decode_value(data, _TYPES.uint64_type)
        return registry.get(oid) if oid else None
    if isinstance(typ, EnumerationType):
        return Decoder._decode_value(data, _TYPES.sint32_type)
    if isinstance(typ, ValueType):
        return Decoder._decode_value(data, typ)
    if isinstance(typ, (StreamType, EventType)):
        return Decoder._decode_value(data, _TYPES.uint64_type)
    if isinstance(typ, MessageType):
        return Decoder.decode_message(data, typ.python_type)
    if isinstance(typ, (TupleType, StructType)):
        msg = KRPC.Tuple()
        msg.ParseFromString(data)
        return tuple(_decode_item(i, t, registry) for i, t in zip(msg.items, _members(typ)))
    if isinstance(typ, (ListType, SetType)):
        msg = KRPC.List() if isinstance(typ, ListType) else KRPC.Set()
        msg.ParseFromString(data)
        return [_decode_item(i, typ.value_type, registry) for i in msg.items]
    if isinstance(typ, DictionaryType):
        msg = KRPC.Dictionary()
        msg.ParseFromString(data)
        return {_decode_item(e.key, typ.key_type, registry):
                _decode_item(e.value, typ.value_type, registry) for e in msg.entries}
    raise TypeError("cannot decode %s" % typ)


def encode(value, typ):
    if isinstance(typ, ClassType):
        oid = value._object_id if value is not None else 0
        return Encoder._encode_value(oid, _TYPES.uint64_type)
    if isinstance(typ, EnumerationType):
        return Encoder._encode_value(int(value), _TYPES.sint32_type)
    if isinstance(typ, ValueType):
        if typ.protobuf_type.code in (KRPC.Type.DOUBLE, KRPC.Type.FLOAT):
            value = float(value)
        elif typ.protobuf_type.code == KRPC.Type.BOOL:
            value = bool(value)
        return Encoder._encode_value(value, typ)
    if isinstance(typ, (StreamType, EventType)):
        return Encoder._encode_value(int(value), _TYPES.uint64_type)
    if isinstance(typ, MessageType):
        return value.SerializeToString()
    if isinstance(typ, (TupleType, StructType)):
        msg = KRPC.Tuple()
        msg.items.extend(_encode_item(v, t) for v, t in zip(value, _members(typ)))
        return msg.SerializeToString()
    if isinstance(typ, ListType):
        msg = KRPC.List()
        msg.items.extend(_encode_item(v, typ.value_type) for v in value)
        return msg.SerializeToString()
    if isinstance(typ, SetType):
        msg = KRPC.Set()
        msg.items.extend(_encode_item(v, typ.value_type) for v in value)
        return msg.SerializeToString()
    if isinstance(typ, DictionaryType):
        msg = KRPC.Dictionary()
        for k in sorted(value):
            e = msg.entries.add()
            e.key = _encode_item(k, typ.key_type)
            e.value = _encode_item(value[k], typ.value_type)
        return msg.SerializeToString()
    raise TypeError("cannot encode %s" % typ)


def _decode_item(data, typ, registry):
    if not typ.nullable:
        return decode(data, typ, registry)
    return decode(data[1:], typ, registry) if data[0] else None


def _encode_item(value, typ):
    if not typ.nullable:
        return encode(value, typ)
    return b"\x00" if value is None else b"\x01" + encode(value, typ)
