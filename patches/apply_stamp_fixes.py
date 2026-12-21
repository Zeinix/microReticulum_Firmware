# Applies our fixes on top of the pinned microReticulum PR #117 commit:
#   - stamp fixes for RNS 1.6.2 transport nodes
#   - queued outgoing resources (a second multi-part reply on a link was dropped)
# Remove together with the pin once the fixes are merged upstream.
import os
import subprocess

Import("env")

lib = os.path.join(env.subst("$PROJECT_LIBDEPS_DIR"), env.subst("$PIOENV"), "microReticulum")
patches = [
    os.path.join(env.subst("$PROJECT_DIR"), "patches", name)
    for name in (
        "microReticulum-b27add8f-stamp-fixes.patch",
        "microReticulum-b27add8f-resource-queue.patch",
    )
]


def git_apply(patch, *args):
    return subprocess.run(["git", "apply", *args, patch], cwd=lib, capture_output=True, text=True)


for patch in patches:
    name = os.path.basename(patch)
    if git_apply(patch, "--reverse", "--check").returncode == 0:
        print("Already applied:", name)
        continue
    result = git_apply(patch)
    if result.returncode != 0:
        print("Could not apply", name, "to", lib)
        print(result.stderr)
        env.Exit(1)
    print("Applied:", name)
