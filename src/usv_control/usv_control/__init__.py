#!/usr/bin/env python3
"""H-7 USV Motion Control Package.

Controllers:
- MPC heading controller (Nomoto model)
- Speed controller (thrust-demand model)
- Thrust allocator (twin-engine differential)
- Safety monitor (geofence, comm loss, sensor failure)
"""
