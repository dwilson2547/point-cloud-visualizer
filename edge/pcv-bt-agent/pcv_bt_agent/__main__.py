#!/usr/bin/env python3
"""pcv-bt-agent entry point: `pcv-bt-agent [config-path]` (default /etc/pcv/edge.conf)."""

import asyncio
import sys
from pathlib import Path

from .agent import main


if __name__ == "__main__":
    config = Path(sys.argv[1]) if len(sys.argv) > 1 else None
    asyncio.run(main(config))
