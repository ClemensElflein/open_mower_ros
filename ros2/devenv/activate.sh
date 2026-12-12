# Pixi runs this script for interactive shells and single commands.
# A build must not use its own previous install as a dependency.
if [[ -z ${OPENMOWER_BUILD:-} && -r "$PIXI_PROJECT_ROOT/../install/setup.bash" ]]; then
    source "$PIXI_PROJECT_ROOT/../install/setup.bash"
fi
