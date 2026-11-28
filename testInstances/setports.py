#!/usr/bin/env python3
"""setports.py <kRPC settings.cfg> <rpc_port> [<stream_port>]

kRPC 0.8 serves RPCs and streams on one TCP port, ``tcpip_port`` (and
``tcpip_address``); the stream port argument is accepted and ignored.  The
settings are not flat keys.  They live as

    Item { key = tcpip_port
           value = 50000 }

inside servers/Item/settings, so the value line has to be rewritten by its
position after the matching key line rather than by name.
"""
import re
import sys

path, rpc = sys.argv[1], sys.argv[2]
want = {"tcpip_port": rpc}

lines = open(path).read().split("\n")
pending = None
changed = {}
for i, line in enumerate(lines):
    m = re.match(r"(\s*)key = (\S+)\s*$", line)
    if m:
        pending = m.group(2)
        continue
    m = re.match(r"(\s*)value = (.*)$", line)
    if m and pending in want:
        lines[i] = "%svalue = %s" % (m.group(1), want[pending])
        changed[pending] = want[pending]
    pending = None

missing = sorted(set(want) - set(changed))
if missing:
    sys.exit("setports: could not find %s in %s (kRPC 0.8 keys)" % (missing, path))

text = "\n".join(lines)
# Only the TCP/IP server: a copied WebSockets server keeps one port on every
# instance, and all but one fail to bind it.
text = re.sub(r"\n\t*Item\n\t*\{\n(?:(?!\t\tItem\n)[^\n]*\n)*?"
              r"\t*protocol = ProtocolBuffersOverWebsockets\n"
              r"\t*settings\n\t*\{\n(?:\t*Item\n\t*\{\n[^{}]*\n\t*\}\n)*"
              r"\t*\}\n\t*\}", "", text)
open(path, "w").write(text)
print("  kRPC   : tcpip_port=%s" % changed["tcpip_port"])
