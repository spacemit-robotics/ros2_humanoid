#!/usr/bin/env bash
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
prefix="$HOME/spacemit_robot/output/staging"
config="$HOME/.config/systemd/user"
root="$HOME/.ros/g1_web"
if [[ ! -x "$prefix/lib/humanoid/g1_navigation_web" || ! -s "$prefix/share/humanoid/web/g1/static/app.js" ]]; then
    echo "Build humanoid with m -R first." >&2
    exit 1
fi
if systemctl --user is-active --quiet g1-navigation.service; then
    echo "Stop the managed navigation stack before upgrading." >&2
    exit 1
fi
install -d -m 700 "$root"
mkdir -p "$config"
for unit in g1-web g1-navigation; do
    install -m 644 "$prefix/share/humanoid/web/g1/systemd/$unit.service" "$config/"
done
if [[ "$(loginctl show-user "$USER" -p Linger --value)" != yes ]]; then
    sudo loginctl enable-linger "$USER"
fi
systemctl --user daemon-reload
systemctl --user enable g1-web.service
systemctl --user restart g1-web.service
