"""Stamp the benchmark firmware with the commit it is built from.

Sets:
  BENCH_COMMIT  full hash of HEAD, or "unknown" outside a git repository
  BENCH_DIRTY   1 if `git status --porcelain` shows anything (untracked files included), else 0
  BENCH_ENV     the PlatformIO environment
"""

import subprocess

Import("env", "projenv")  # noqa: F821  # ty: ignore[unresolved-reference]
env = globals()["env"]  # read back to make them visible to linters
projenv = globals()["projenv"]  # read back to make them visible to linters


def git(*args):
    result = subprocess.run(
        ["git", *args],
        check=False,  # a failure means "not a git repository", handled below
        cwd=env.subst("$PROJECT_DIR"),
        capture_output=True,
        text=True,
    )
    return result.stdout.strip() if result.returncode == 0 else None


commit = git("rev-parse", "HEAD")
status = git("status", "--porcelain")

projenv.Append(
    CPPDEFINES=[
        ("BENCH_COMMIT", env.StringifyMacro(commit or "unknown")),
        ("BENCH_DIRTY", 0 if commit and status == "" else 1),
        ("BENCH_ENV", env.StringifyMacro(env.subst("$PIOENV"))),
    ]
)
