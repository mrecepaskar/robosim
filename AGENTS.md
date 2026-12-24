# For AI agents

robosim is a robot simulator: Unreal's pictures, Gazebo's topics, PX4 inside.

On the owner's own computer (`~/projects/beyin/AGENTS.md` exists): genel kurallar orada, önce onu oku. Elsewhere, skip this line.

## Install it for a user

1. Look at the system: `. /etc/os-release; echo $PRETTY_NAME; uname -m; ls /usr/share/vulkan/icd.d; df -h ~`. Needed: Ubuntu 24.04, x86_64, a Vulkan
   driver, 4 GB free. Tell the user when something differs; ask before installing drivers or using sudo.
2. `./install.sh --mcp` (without `--mcp` when the user has no Claude Code). It takes minutes: the archive is large. It needs no root.
   When it cannot fetch the package because there is no release, a file from the user works: `./install.sh --from FILE --mcp`.
3. Try it: `~/.local/bin/robosim --list`, then
   `timeout -k 5 20 ~/.local/bin/robosim industrial_yard --headless; echo $?` (124 is right: it ran until the time was up).
4. Tell the user to start a new session, so that the tools of `robosim` appear. Until then `python3 scripts/mcp_test.py ~/.local/share/robosim /tmp/robosim_test headless`
   shows that they work.

## Use it

With the tools: `status`, `list_library`, `start`, `takeoff`, `picture`, `fly_to`, `land`, `stop`; more in [docs/ai_agents.md](docs/ai_agents.md).
Without them: `robosim --help`, [docs/first_steps.md](docs/first_steps.md), [docs/python.md](docs/python.md).

## Change it

- Building needs Gazebo Harmonic, for the pictures also Unreal Engine 5.9, for flights PX4: README, "Build and test", "Unreal", "The package".
- A shell without ROS: `env -i HOME=$HOME PATH=/usr/bin:/bin cmake -B build && ... cmake --build build -j4 && ... ctest --test-dir build`.
- The core (`src/`, `include/`) knows nothing of Unreal; `include/robosim/core.h` is the only way between them.
- No GPL code, and nothing of Unreal's `Developer` or `Editor` folders in the package: [docs/licensing.md](docs/licensing.md).
- A change of behaviour comes with a test in `tests/`.
