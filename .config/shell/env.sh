# Shared environment (POSIX .) — sourced from ~/.bashrc for now.
# Later: add one line in ~/.zshrc to source this file when you switch to zsh.
# Keep shell-specific settings in ~/.bashrc or ~/.zshrc only.

if [ -f /opt/ros/jazzy/setup.sh ]; then
  . /opt/ros/jazzy/setup.sh
fi
if [ -f "${HOME}/vicpinky_ws/install/setup.sh" ]; then
  . "${HOME}/vicpinky_ws/install/setup.sh"
fi
