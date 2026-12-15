#!/usr/bin/env python3
"""Check that log messages start with LogPrefix().

A source file that defines LogPrefix() names the vehicle or camera in its
log messages. In such a file every gzmsg, gzwarn, gzerr, gzdbg and gzlog
statement must stream LogPrefix(), or a variable named logPrefix, first:

    gzwarn << this->dataPtr->LogPrefix() << "...";

A message that cannot have the prefix, such as an error raised before the
name is known, is allowed when the line above it holds a comment starting
with "log-prefix:" that says why:

    // log-prefix: the model is not known yet
    gzerr << "ArduPilotPlugin should be attached to a model entity.\\n";

Files without LogPrefix() are not checked.

Usage: scripts/check_log_prefix.py [file ...]
Without arguments, all tracked .cc and .hh files are checked.
"""

import re
import subprocess
import sys

DEFINES_PREFIX = re.compile(r"\bstd::string\s+LogPrefix\s*\(\s*\)")
LOG_STREAM = re.compile(r"\bgz(?:msg|warn|err|dbg|log)\s*<<\s*(.*)")
PREFIX_FIRST = re.compile(r"^[\w:.>\-]*(?:LogPrefix\s*\(\s*\)|[Ll]ogPrefix\b)")
ALLOW = re.compile(r"^\s*//\s*log-prefix:\s*\S")


def check(path):
    """Return the log statements in path that do not start with the prefix."""
    try:
        with open(path, encoding="utf-8") as f:
            lines = f.read().splitlines()
    except (OSError, UnicodeDecodeError):
        return []
    if not any(DEFINES_PREFIX.search(line) for line in lines):
        return []
    errors = []
    for i, line in enumerate(lines):
        code = line.split("//", 1)[0]
        match = LOG_STREAM.search(code)
        if not match:
            continue
        first = match.group(1).strip()
        if not first and i + 1 < len(lines):
            # gzmsg alone on its line, the first item on the next one
            first = lines[i + 1].strip().lstrip("<").strip()
        if PREFIX_FIRST.match(first):
            continue
        if i > 0 and ALLOW.match(lines[i - 1]):
            continue
        errors.append(f"{path}:{i + 1}: log message without LogPrefix(): "
                      f"{line.strip()}")
    return errors


def main(argv):
    files = argv[1:]
    if not files:
        files = subprocess.run(
            ["git", "ls-files", "*.cc", "*.hh"], check=True,
            capture_output=True, text=True).stdout.split()
    errors = [e for path in files for e in check(path)]
    for e in errors:
        print(e)
    if errors:
        print("Start the message with LogPrefix(), or explain the exception "
              "with a '// log-prefix: <reason>' comment on the line above.")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
