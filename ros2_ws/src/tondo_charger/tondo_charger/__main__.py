"""Allow running the node with ``python3 -m tondo_charger``."""

import sys

from .charger_node import main

if __name__ == '__main__':
    sys.exit(main())
