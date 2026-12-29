#!/usr/bin/env python3
"""OpenSSH SSH_ASKPASS helper (`talos-ssh-askpass`), cross-platform stdlib only.

Replaces temporary `.cmd` and `.sh` askpass wrappers so OpenSSH can read the
SystemCore / companion password from `_TALOS_SSH_ASKPASS_SECRET` without ever
generating shell or batch scripts.

Strictly Python 3.9+ stdlib syntax.
"""

import os
import sys
from typing import List, Optional

ASKPASS_SECRET_ENV_VAR = "_TALOS_SSH_ASKPASS_SECRET"


def main(argv: Optional[List[str]] = None) -> int:
    args = sys.argv[1:] if argv is None else list(argv)
    prompt = " ".join(args).lower()
    if "password" not in prompt:
        return 1
    secret = os.environ.get(ASKPASS_SECRET_ENV_VAR)
    if secret is None:
        return 1
    sys.stdout.write(secret + "\n")
    sys.stdout.flush()
    return 0


if __name__ == "__main__":
    sys.exit(main())
