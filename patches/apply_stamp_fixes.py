# Applies the stamp fixes on top of the pinned microReticulum PR #117 commit.
# Remove together with the pin once the fixes are merged upstream.
import os
import subprocess

Import("env")

lib = os.path.join(env.subst("$PROJECT_LIBDEPS_DIR"), env.subst("$PIOENV"), "microReticulum")
patch = os.path.join(env.subst("$PROJECT_DIR"), "patches", "microReticulum-b27add8f-stamp-fixes.patch")


def git_apply(*args):
    return subprocess.run(["git", "apply", *args, patch], cwd=lib, capture_output=True, text=True)


if git_apply("--reverse", "--check").returncode == 0:
    print("Stamp fixes already applied")
else:
    result = git_apply()
    if result.returncode != 0:
        print("Could not apply stamp fixes to", lib)
        print(result.stderr)
        env.Exit(1)
    print("Applied stamp fixes")
