"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V6 (EPS build 0x16) is the one angle EPS firmware, for every Mazda with the KSD5 EPS (owner, 2026-12-27): Install writes it on a
stock unit, Update over any earlier release of ours. The earlier releases keep their patches and their lines in releases.json, so
that a unit that holds one is recognised, finished, repaired and restored; none of them is installed any more.
Which image is V6: session.V6_RESULT_SHA256.

fork: V6 here is the local V6.1, more torque at low speed than upstream's V6. Upstream's is there too, by an action of its own
("install_v6", session.V6_OTHER_SHA256): never an update, never chosen by the kit.
"""

# what the flash tool offers and the onroad alert asks for (selfdrived events_zp EPS_UPDATE_TEXT)
OFFERED_NAME = "V6.1"
OTHER_NAME = "V6"           # fork: upstream's V6, only by the driver's own choice
