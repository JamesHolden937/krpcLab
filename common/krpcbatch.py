"""Many kRPC calls in one round trip.

The protocol's ``Request`` carries a *list* of procedure calls and the server
answers them all in one ``Response``; the Python client only ever sends one.
A round trip costs a server frame's attention whatever it carries, so a loop
that asks fourteen questions in a row (a row of the aero table) pays fourteen
waits for what one could answer -- and on a loaded farm the waits are most of
a tick.  The answers also come from the same moment of the game, which
fourteen separate calls do not.

``batch(conn, [(fn, args), ...])`` returns the results in order, with
``None`` for a call the server refused: a missing answer must not look like a
good one, and the caller's per-call ``except: continue`` becomes ``if r is
None: continue``.

Only reads with no side effects belong in one batch; a setter cannot be built
into a call this way (``Connection.get_call`` refuses it).
"""


def batch(conn, calls):
    """``calls``: ``(bound_method, args_tuple)`` pairs; results in order."""
    if not calls:
        return []
    # Imported here: the offline tests import this module and have no krpc.
    import krpc.schema.KRPC_pb2 as KRPC
    from krpc.decoder import Decoder
    request = KRPC.Request()
    types = []
    for fn, args in calls:
        request.calls.append(conn.get_call(fn, *args)._message)
        types.append(conn._get_return_type(fn, *args))
    response = conn._session.call(request, False)
    if response.HasField("error"):
        raise conn._build_error(response.error)
    pairs = [(r.error if r.HasField("error") else None,
              None if r.is_null else r.value)
             for r in response.results]
    out = []
    for (err, value), typ in zip(pairs, types):
        if err is not None or typ is None or value is None:
            out.append(None)
        else:
            out.append(Decoder.decode(conn, value, typ))
    return out


def ask(conn, calls, batched=True):
    """``batch`` on a real client, else one call at a time with the same
    ``None``-for-a-refusal contract -- for ``batched=False`` and for the
    offline tests' fakes, which have no wire to put a batch on."""
    if batched and hasattr(conn, "_session"):
        return batch(conn, calls)
    out = []
    for fn, args in calls:
        try:
            out.append(fn(*args))
        except Exception:                               # noqa: BLE001
            out.append(None)
    return out
