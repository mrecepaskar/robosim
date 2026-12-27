#!/usr/bin/env bash
# Installs the finished robosim for this user: no root, no Unreal, no Gazebo, no PX4 needed.
# usage: install.sh [--from ARCHIVE] [--to FOLDER] [--mcp]
#   --from  a robosim-linux-x86_64.tar.zst that is here already (default: the latest release on GitHub)
#   --to    where it goes (default: ~/.local/share/robosim); an older robosim there is replaced
#   --mcp   also tells Claude Code about it, so that it can use the simulator
# Run again to update. To remove it: delete that folder, ~/.local/bin/robosim and ~/.local/share/applications/robosim.desktop.
set -euo pipefail
NAME=robosim-linux-x86_64.tar.zst; RELEASE="${ROBOSIM_RELEASE:-https://github.com/mrecepaskar/robosim/releases/latest/download}"
FROM=; TO="$HOME/.local/share/robosim"; MCP=
fail() { echo "install: $*" >&2; exit 1; }
while [ $# -gt 0 ]; do
  case "$1" in
    --from) FROM="$(realpath -e "${2:?}")"; shift ;;
    --to) TO="$(realpath -m "${2:?}")"; shift ;;
    --mcp) MCP=1 ;;
    *) sed -n '2,7s/^# \?//p' "$0"; exit 2 ;;
  esac; shift
done
[ "$(uname -m)" = x86_64 ] || fail "this package is for x86_64 processors, not $(uname -m)"
# In a shell of its own: that file sets NAME, too.
SYSTEM="$(. /etc/os-release 2>/dev/null; echo "${ID:-} ${VERSION_ID:-}")"
[ "$SYSTEM" = "ubuntu 24.04" ] || echo "install: warning: tried on Ubuntu 24.04 only, this is ${SYSTEM}. It needs glibc 2.39 or newer." >&2
for p in tar zstd python3; do command -v $p >/dev/null || fail "$p is missing: sudo apt install $p"; done
compgen -G '/usr/share/vulkan/icd.d/*.json' >/dev/null || compgen -G '/etc/vulkan/icd.d/*.json' >/dev/null ||
  echo "install: warning: no Vulkan driver found. Without one only --headless works. AMD and Intel: sudo apt install mesa-vulkan-drivers; NVIDIA: its own driver." >&2
if [ -e "$TO" ] && [ ! -f "$TO/.robosim-package" ]; then fail "$TO is there already and is not a robosim package"; fi
mkdir -p "$(dirname "$TO")" "$HOME/.local/bin"
[ "$(df --output=avail -B1G "$(dirname "$TO")" | tail -1)" -ge 4 ] || fail "4 GB of free disk space are needed at $(dirname "$TO")"

WORK="$(mktemp -d "$(dirname "$TO")/.robosim-new.XXXX")"; trap 'rm -rf "$WORK"' EXIT
if [ -z "$FROM" ]; then
  command -v curl >/dev/null || fail "curl is missing: sudo apt install curl"
  FROM="$WORK/$NAME"; echo "install: fetching $RELEASE/$NAME"
  curl -fL --retry 3 -o "$FROM" "$RELEASE/$NAME" || fail "cannot fetch it. No release yet? Build it from source: see README.md"
  curl -fsSL --retry 3 -o "$FROM.sha256" "$RELEASE/$NAME.sha256" || fail "cannot fetch the checksum"
fi
if [ -f "$FROM.sha256" ]; then (cd "$(dirname "$FROM")" && sha256sum -c --status "$(basename "$FROM").sha256") || fail "the archive is damaged, its checksum differs"; fi
echo "install: unpacking"
tar --zstd -xf "$FROM" -C "$WORK"
[ -x "$WORK/robosim/robosim" ] && [ -f "$WORK/robosim/.robosim-package" ] || fail "that is no robosim archive"
"$WORK/robosim/robosim" --list >/dev/null || fail "the unpacked robosim does not start"
[ ! -e "$TO" ] || mv "$TO" "$WORK/old"
mv "$WORK/robosim" "$TO"
ln -sfn "$TO/robosim" "$HOME/.local/bin/robosim"
# Its place among the programs of the desktop, with the icon.
SHARE="${XDG_DATA_HOME:-$HOME/.local/share}"; ICON="$TO/assets/ui/robosim_256.png"
if [ -f "$ICON" ]; then
  mkdir -p "$SHARE/applications" "$SHARE/icons/hicolor/256x256/apps"
  cp "$ICON" "$SHARE/icons/hicolor/256x256/apps/robosim.png"
  printf '%s\n' '[Desktop Entry]' 'Type=Application' 'Name=robosim' 'Comment=Robot simulator with PX4, Gazebo and ROS 2' 'Comment[tr]=PX4, Gazebo ve ROS 2 ile robot simülatörü' \
    "Exec=\"$TO/robosim\"" 'Icon=robosim' 'Terminal=false' 'Categories=Development;Science;Robotics;' 'StartupWMClass=robosim' >"$SHARE/applications/robosim.desktop"
  ! command -v update-desktop-database >/dev/null || update-desktop-database -q "$SHARE/applications" || true
fi
echo "install: ok, $TO, started with $HOME/.local/bin/robosim, or from the programs of the desktop"
case ":$PATH:" in *":$HOME/.local/bin:"*) ;; *) echo "install: ~/.local/bin is not on your PATH; open a new terminal or use the whole path" ;; esac
if [ -n "$MCP" ]; then
  command -v claude >/dev/null || fail "the program claude is not installed; tell your AI client to run: $HOME/.local/bin/robosim mcp"
  claude mcp remove --scope user robosim >/dev/null 2>&1 || true
  claude mcp add --scope user robosim -- "$HOME/.local/bin/robosim" mcp
else
  echo "install: for AI agents: claude mcp add --scope user robosim -- $HOME/.local/bin/robosim mcp"
fi
