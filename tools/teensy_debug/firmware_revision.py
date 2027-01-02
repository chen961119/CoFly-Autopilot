"""Embed the checked-out commit, independent of local flags or uncommitted edits."""
from pathlib import Path
import re
import subprocess

Import("env")

try:
    commit = subprocess.check_output(
        ["git", "-C", env.subst("$PROJECT_DIR"), "rev-parse", "--verify", "HEAD"],
        stderr=subprocess.DEVNULL, text=True,
    ).strip()
except (OSError, subprocess.CalledProcessError):
    commit = ""
if not re.fullmatch(r"[0-9a-f]{40}", commit):
    print("Warning: no Git HEAD available for the flight controller version")
    commit = "unknown"

# A build-local header lets SCons rebuild only the consumers when HEAD changes.
folder = Path(env.subst("$BUILD_DIR")) / "generated"
folder.mkdir(parents=True, exist_ok=True)
header = folder / "cofly_build_git.h"
content = f'#define COFLY_GIT_COMMIT "{commit}"\n'.encode("ascii")
if not header.exists() or header.read_bytes() != content:
    header.write_bytes(content)
env.Append(CPPPATH=[str(folder)])
