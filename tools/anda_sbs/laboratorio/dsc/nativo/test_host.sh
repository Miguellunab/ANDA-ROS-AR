#!/bin/bash
set -eu
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir "$tmp/linux"
touch "$tmp/linux/moduleparam.h" "$tmp/linux/jiffies.h"
cc -std=gnu11 -Wall -Werror -I"$tmp" -I"$1/generated" "$(dirname "$0")/test_host.c" -o "$tmp/check"
"$tmp/check"
