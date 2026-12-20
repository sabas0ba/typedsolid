"""`python -m typedsolid` の入口。"""

import sys

from .cli import main

if __name__ == "__main__":
    raise SystemExit(main())
