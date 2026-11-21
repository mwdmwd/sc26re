#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
set -eu

count=$(git rev-list --count HEAD 2>/dev/null || printf 0)
printf 'F055%04X\n' "$((count & 0xffff))"
