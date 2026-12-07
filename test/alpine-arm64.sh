#!/bin/sh
# Fetches Alpine Linux's aarch64 netboot kernel and initramfs for testing
# the arm64 build of hyperkit.
set -eu
BASE=https://dl-cdn.alpinelinux.org/alpine/latest-stable/releases/aarch64/netboot
DIR=$(dirname "$0")/arm64
mkdir -p "$DIR"
for f in vmlinuz-virt initramfs-virt; do
	[ -s "$DIR/$f" ] || curl -fsSL -o "$DIR/$f" "$BASE/$f"
done
