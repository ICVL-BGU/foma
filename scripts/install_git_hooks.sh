#!/usr/bin/env bash
# Run the unit tests before every commit in this clone.
cd "$(git rev-parse --show-toplevel)" && git config core.hooksPath .githooks && \
  echo "Git hooks installed: unit tests run before every commit."
