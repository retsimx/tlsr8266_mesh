#!/bin/sh
# Bumps BUILD_VERSION in a product's version file.
#
# Usage: sdk/increment_version.sh [VERSION_FILE]
#
# VERSION_FILE defaults to rust/src/version.rs, the shipping light product's
# single source of truth for the image header version word. A product that
# builds with its own --version-file (such as the fixture product's
# rust/crates/fixture-product/src/version.rs) passes that file here. The path
# may be absolute or relative to the repository root.
#
# The version reaches the image header through `ld.lld --defsym BUILD_VERSION`
# into tlsr8266-hal/src/rt/mod.rs, so nothing else has to be regenerated.
#
# The image header is crystal-free: the firmware detects the external crystal at
# boot, so there is no build-time crystal bit to stamp and bit 31 of the version
# word is always clear. Extra arguments are rejected so a stale caller fails
# loudly instead of silently mis-stamping the header.
set -eu

if [ "$#" -gt 1 ]; then
	echo "usage: $0 [VERSION_FILE]" >&2
	exit 2
fi

cd "$(dirname "$0")/.."
version_file=${1:-rust/src/version.rs}

if [ ! -f "$version_file" ]; then
	echo "error: no such version file: $version_file" >&2
	exit 1
fi

oldnum=$(sed -n 's/^pub const BUILD_VERSION: u32 = \([0-9][0-9]*\);$/\1/p' "$version_file")
if [ -z "$oldnum" ]; then
	echo "error: no 'pub const BUILD_VERSION: u32 = <N>;' line in $version_file" >&2
	exit 1
fi

newnum=$((oldnum + 1))
sed -i "s/^pub const BUILD_VERSION: u32 = $oldnum;\$/pub const BUILD_VERSION: u32 = $newnum;/" "$version_file"

echo "BUILD_VERSION: $oldnum -> $newnum"
